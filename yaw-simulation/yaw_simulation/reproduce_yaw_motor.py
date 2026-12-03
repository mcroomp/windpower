"""Fit an empirical motor response, then close an unforced arduloop yaw loop.

This is an offline hypothesis test, not a hardware twin or a tuning tool.
Motor fitting uses recorded commands; autonomous simulations never use them.

NPZ inputs have vehicle boot seconds in column zero: gyro [t,roll,pitch,yaw]
in deg/s; servo [t,PWM9]; esc [t,RPM,RawRPM]; pid
[t,target,actual,error,P,I,D,FF,DFF,flags] with rates in rad/s;
observer [t,trim,command,gyro_deg_s]; attitude_error [t,tilt,twist] in degrees.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
from collections.abc import Callable
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Protocol

import matplotlib.pyplot as plt
import numpy as np
from lupa import lua54
from numpy.typing import NDArray
from scipy import optimize, signal

from analysis.yaw_digital_twin import DEFAULT_YAW_SLOPE_RPM_PER_US, MAX_STREAM_GAP_S
from arduloop.guided import _ACCEL_Y_MAX, _ACCEL_Y_MIN, _sqrt_controller
from arduloop.pid import AC_PID
from yaw_simulation.notch_params import rate_axis_params

type Array = NDArray[np.float64]


class MotorResponse(Protocol):
    @property
    def delay_s(self) -> float: ...

    def advance(self, rpm: float, command: float, dt: float) -> float: ...


@dataclass(frozen=True)
class YawInitialState:
    heading_deg: float = 0
    rate_deg_s: float = 0
    command: float = 0
    integral: float = 0
    filtered_error_rad_s: float | None = None
    target_rate_deg_s: float = 0


@dataclass(frozen=True)
class Motor:
    scale_rpm: float
    exponent: float
    drive_tau_s: float
    coast_tau_s: float
    delay_s: float

    def advance(self, rpm: float, command: float, dt: float) -> float:
        target = self.scale_rpm * command**self.exponent
        tau = self.drive_tau_s if command > 0 else self.coast_tau_s
        return rpm + -math.expm1(-dt / tau) * (target - rpm)


@dataclass(frozen=True)
class Segment:
    time: Array
    command: Array
    rpm: Array


def nearest_indices(time: Array, target: Array) -> NDArray[np.intp]:
    right = np.searchsorted(time, target).clip(0, len(time) - 1)
    left = (right - 1).clip(0)
    return np.where(abs(time[left] - target) < abs(time[right] - target), left, right)


def spans(values: Array, start: float, end: float) -> list[Array]:
    chosen = values[(values[:, 0] >= start) & (values[:, 0] < end)]
    return [
        part for part in np.split(chosen, np.flatnonzero(np.diff(chosen[:, 0]) > MAX_STREAM_GAP_S) + 1)
        if len(part) >= 2
    ]


def segments(servo: Array, esc: Array, start: float, end: float, dt: float) -> list[Segment]:
    result = []
    for part in spans(servo, start, end):
        for rpm in spans(esc, start, end):
            lo, hi = max(part[0, 0], rpm[0, 0]), min(part[-1, 0], rpm[-1, 0])
            if hi - lo < 0.6:
                continue
            time = np.arange(lo, hi, dt)
            result.append(Segment(
                time,
                (np.interp(time, part[:, 0], part[:, 1]) - 1000) / 1000,
                np.interp(time, rpm[:, 0], rpm[:, 2]),
            ))
    if not result:
        raise ValueError("No overlapping dropout-free motor segments")
    return result


def driven_motor(model: MotorResponse, section: Segment, *, load_ramp_per_s: float = 0) -> Array:
    dt = float(np.median(np.diff(section.time)))
    delay_steps = model.delay_s / dt
    whole, fraction = math.floor(delay_steps), delay_steps % 1
    output = np.empty(len(section.time))
    rpm = float(section.rpm[0])
    output[0] = rpm
    for i in range(1, len(output)):
        j = i - 1 - whole
        recent = float(section.command[max(j, 0)])
        previous = float(section.command[max(j - 1, 0)])
        load = load_ramp_per_s * float(section.time[i - 1] - section.time[0])
        # Split the delayed edge; interpolating throttle spuriously powers an off interval.
        rpm = model.advance(rpm, previous - load, dt * fraction)
        rpm = model.advance(rpm, recent - load, dt * (1 - fraction))
        output[i] = rpm
    return output


def motor_residuals(model: Motor, sections: list[Segment]) -> Array:
    return np.concatenate([
        (driven_motor(model, part) - part.rpm)[
            np.searchsorted(part.time, part.time[0] + 0.25)::
            max(1, round(0.01 / float(np.median(np.diff(part.time)))))
        ]
        for part in sections
    ])


def fit_motor(sections: list[Segment]) -> tuple[Motor, dict]:
    def decode(x: Array) -> Motor:
        return Motor(
            scale_rpm=float(math.exp(x[0])), exponent=float(x[1]),
            drive_tau_s=float(math.exp(x[2])), coast_tau_s=float(math.exp(x[3])),
            delay_s=float(x[4]),
        )

    lower = [math.log(200), 0.2, math.log(0.0025), math.log(0.005), 0]
    upper = [math.log(20000), 1.4, math.log(0.2), math.log(1), 0.07]
    candidates = []
    for scale, exponent, drive, coast, delay in [
        (1000, 0.5, 0.01, 0.12, 0.005),
        (3000, 1.0, 0.02, 0.1, 0.015),
        (700, 0.3, 0.04, 0.2, 0.025),
    ]:
        solution = optimize.least_squares(
            lambda x: motor_residuals(decode(x), sections),
            [math.log(scale), exponent, math.log(drive), math.log(coast), delay],
            bounds=(lower, upper), loss="soft_l1", f_scale=30,
            max_nfev=160, diff_step=1e-4,
        )
        if not solution.success:
            raise RuntimeError(f"Motor optimization did not converge: {solution.message}")
        model = decode(solution.x)
        candidates.append((float(solution.cost), model, {
            "model": asdict(model), "robust_cost": float(solution.cost),
            "evaluations": int(solution.nfev),
            "active_bounds": solution.active_mask.tolist(),
        }))
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1], {"candidates": [item[2] for item in candidates]}


def captured_observer(script: Path, params: dict[str, float], seed: float) -> Callable[[float, float], float]:
    text = script.read_text(encoding="utf-8")
    start = text.index("local function yaw_trim_step(")
    end = text.index("local function yaw_output_throttle(", start)
    slope = params["RAWES_YAW_SLP"]
    if slope == 0:
        slope = DEFAULT_YAW_SLOPE_RPM_PER_US
    if slope <= 0 or params["RAWES_YFF_TAU"] <= 0:
        raise ValueError("Invalid captured observer parameters")
    runtime = lua54.LuaRuntime(unpack_returned_tuples=True)
    step = runtime.execute(
        f"local YFF_A = {slope * 1000 * math.tau / 60!r}\n"
        f"local YFF_TAU = {params['RAWES_YFF_TAU']!r}\n"
        f"local YFF_MAX = {params['RAWES_YFF_MAX']!r}\n"
        f"local _yaw_ff_trim = {seed!r}\n"
        + text[start:end] + "\nreturn yaw_trim_step"
    )
    if not callable(step):
        raise TypeError("Captured Lua observer did not return a callable")

    def update(command: float, gyro: float) -> float:
        value = step(0.01, command, gyro)
        if not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ValueError("Captured Lua observer returned a non-finite numeric result")
        return float(value)

    return update


def simulate(
    model: MotorResponse, params: dict[str, float], observer: Callable[[float, float], float],
    *, rpm_balance: float, yaw_deg_s_per_rpm: float, trim_seed: float,
    duration_s: float = 25, fixed_trim: bool = False, extra_gyro_filter: bool = False,
    initial: YawInitialState = YawInitialState(), load_ramp_per_s: float = 0,
    gyro_noise_deg_s: Array | None = None,
) -> Array:
    """Free-run a scalar heading loop; measured waveforms are not inputs."""
    dt = 1 / params["SCHED_LOOP_RATE"]
    count = round(duration_s / dt)
    if gyro_noise_deg_s is not None and (
        gyro_noise_deg_s.shape != (count,) or not np.isfinite(gyro_noise_deg_s).all()
    ):
        raise ValueError("Gyro noise must contain one finite degree/second value per simulation tick")
    pid = AC_PID(rate_axis_params(params, "YAW"), 1 / dt)
    if initial.filtered_error_rad_s is not None:
        target_seed = math.radians(initial.target_rate_deg_s)
        pid.update_all(target_seed, target_seed - initial.filtered_error_rad_s, dt)
    pid.set_i(initial.integral if params["ATC_RAT_YAW_I"] != 0 else 0)
    coefficients = signal.butter(2, params["INS_GYRO_FILTER"], fs=1 / dt, output="ba")
    if not isinstance(coefficients, tuple) or len(coefficients) != 2:
        raise TypeError("Expected numerator and denominator for the gyro filter")
    b, a = np.asarray(coefficients[0]), np.asarray(coefficients[1])
    zi = signal.lfilter_zi(b, a) * 0.0
    command_history = np.zeros(count)
    delay_steps = model.delay_s / dt
    whole, fraction = math.floor(delay_steps), delay_steps % 1
    rpm = rpm_balance + initial.rate_deg_s / yaw_deg_s_per_rpm
    heading = math.radians(initial.heading_deg)
    accel = math.radians(params["ATC_ACC_Y_MAX"]) * 0.5
    heading_accel = max(_ACCEL_Y_MIN, min(_ACCEL_Y_MAX, accel)) if accel > 0 else 0
    trim, saturated = trim_seed, False
    output = np.empty((count, 9))
    observer_interval = round(0.01 / dt)
    if not math.isclose(observer_interval * dt, 0.01):
        raise ValueError("Controller rate does not divide the captured 100 Hz observer rate")
    for i in range(count):
        time = i * dt
        true_rate = math.radians(yaw_deg_s_per_rpm * (rpm - rpm_balance))
        gyro = true_rate
        if extra_gyro_filter:
            filtered, zi = signal.lfilter(b, a, [true_rate], zi=zi)
            gyro = float(filtered[0])
        if gyro_noise_deg_s is not None:
            gyro += math.radians(float(gyro_noise_deg_s[i]))
        target = _sqrt_controller(-heading, params["ATC_ANG_YAW_P"], heading_accel, dt)
        rate_limit = math.radians(params["ATC_RATE_Y_MAX"])
        if rate_limit > 0:
            target = max(-rate_limit, min(rate_limit, target))
        demand = pid.update_all(target, gyro, dt, limit=saturated, sim_time_s=time)
        mixed = trim + max(-1, min(1, demand))
        command = max(0, min(1, mixed))
        saturated = mixed <= 0 or mixed >= 1
        command_history[i] = command
        if i % observer_interval == 0 and not fixed_trim:
            trim = observer(command, gyro)
        j = i - whole
        recent = command_history[j] if j >= 0 else initial.command
        previous = command_history[j - 1] if j >= 1 else initial.command
        output[i] = [
            time, math.degrees(gyro), command, trim, rpm, math.degrees(heading),
            math.degrees(target), pid.debug.P, pid.debug.I,
        ]
        load = load_ramp_per_s * time
        rpm = model.advance(rpm, float(previous) - load, dt * fraction)
        rpm = model.advance(rpm, float(recent) - load, dt * (1 - fraction))
        heading += true_rate * dt
    if not np.isfinite(output).all():
        raise ValueError("Autonomous model diverged")
    return output


def metrics(values: Array) -> dict[str, float]:
    dt = float(np.median(np.diff(values[:, 0])))
    f, p = signal.welch(values[:, 1], fs=1 / dt, nperseg=min(len(values), round(4 / dt)))
    use = (f >= 0.25) & (f <= 30)
    peak = float(f[use][np.argmax(p[use])])
    return {
        "yaw_std_deg_s": float(values[:, 1].std()),
        "off_fraction": float(np.mean(values[:, 2] <= 0)),
        "command_mean": float(values[:, 2].mean()),
        "command_std": float(values[:, 2].std()),
        "trim_mean": float(values[:, 3].mean()),
        "rpm_mean": float(values[:, 4].mean()),
        "rpm_std": float(values[:, 4].std()),
        "heading_mean_deg": float(values[:, 5].mean()),
        "target_rate_mean_deg_s": float(values[:, 6].mean()),
        "P_rms": float(np.sqrt(np.mean(values[:, 7] ** 2))),
        "I_rms": float(np.sqrt(np.mean(values[:, 8] ** 2))),
        "peak_hz": peak,
    }


def controller_replay(streams: dict[str, Array], params: dict[str, float]) -> dict:
    dt = 1 / params["SCHED_LOOP_RATE"]
    gyro, pid_log = streams["gyro"], streams["pid"]
    servo, observer = streams["servo"], streams["observer"]
    replayed = []
    for part in spans(gyro, gyro[0, 0], gyro[-1, 0] + dt):
        if part[-1, 0] - part[0, 0] < 0.5:
            continue
        pid = AC_PID(rate_axis_params(params, "YAW"), 1 / dt)
        for time in np.arange(part[0, 0], part[-1, 0], dt):
            measured = math.radians(float(np.interp(time, part[:, 0], part[:, 3])))
            target = float(np.interp(time, pid_log[:, 0], pid_log[:, 1]))
            actual_pwm = float(np.interp(time, servo[:, 0], servo[:, 1]))
            trim = float(np.interp(time, observer[:, 0], observer[:, 1]))
            demand = pid.update_all(target, measured, dt, limit=actual_pwm <= 1000, sim_time_s=time)
            if time - part[0, 0] > 0.25:
                replayed.append([time, pid.debug.P, max(0, min(1, demand + trim))])
    replay = np.array(replayed)
    if len(replay) < 100:
        raise ValueError("Insufficient replay coverage")
    index = nearest_indices(replay[:, 0], pid_log[:, 0])
    valid = abs(replay[index, 0] - pid_log[:, 0]) < dt * 1.2
    return {
        "P_pairs": int(valid.sum()),
        "P_RMS_error": float(np.sqrt(np.mean((replay[index[valid], 1] - pid_log[valid, 4]) ** 2))),
        "P_correlation": float(np.corrcoef(replay[index[valid], 1], pid_log[valid, 4])[0, 1]),
        "limitation": "Recorded 10 Hz rate target is interpolated; gaps are reset, not replayed through.",
    }


def fit_kinematics(streams: dict[str, Array], start: float, end: float) -> dict:
    gyro, esc = streams["gyro"], streams["esc"]
    index = nearest_indices(gyro[:, 0], esc[:, 0])
    good = (
        (esc[:, 0] >= start) & (esc[:, 0] < end)
        & (abs(gyro[index, 0] - esc[:, 0]) < 0.005)
    )
    x, y = esc[good, 2], gyro[index[good], 3]
    initial = np.polyfit(x, y, 1)
    solution = optimize.least_squares(
        lambda c: c[0] * x + c[1] - y, initial, loss="soft_l1", f_scale=20,
    )
    if not solution.success or solution.x[0] <= 0:
        raise ValueError("No valid positive motor-RPM/yaw coupling")
    slope, offset = map(float, solution.x)
    return {
        "yaw_deg_s_per_rpm": slope, "rpm_balance": -offset / slope,
        "implied_effective_gear_ratio": 6 / slope,
        "rms_error_deg_s": float(np.sqrt(np.mean(solution.fun**2))),
        "warning": "Empirical same-time relationship; gear ratio, rotor speed and RPM latency are not independently identified.",
    }


def observed_metrics(streams: dict[str, Array], start: float, end: float) -> dict:
    def column(name: str, index: int) -> Array:
        a = streams[name]
        return a[(a[:, 0] >= start) & (a[:, 0] < end), index]

    yaw, command = column("gyro", 3), (column("servo", 1) - 1000) / 1000
    rpm, p, integral = column("esc", 2), column("pid", 4), column("pid", 5)
    time = column("gyro", 0)
    frequencies = np.arange(0.25, 30, 0.025)
    power = signal.lombscargle(time - time[0], yaw - yaw.mean(), math.tau * frequencies, normalize=True)
    return {
        "yaw_std_deg_s": float(yaw.std()), "off_fraction": float(np.mean(command <= 0)),
        "command_mean": float(command.mean()), "command_std": float(command.std()),
        "trim_mean": float(column("observer", 1).mean()),
        "rpm_mean": float(rpm.mean()), "rpm_std": float(rpm.std()),
        "heading_mean_deg": -float(column("attitude_error", 2).mean()),
        "target_rate_mean_deg_s": math.degrees(float(column("pid", 1).mean())),
        "P_rms": float(np.sqrt(np.mean(p**2))), "I_rms": float(np.sqrt(np.mean(integral**2))),
        "peak_hz": float(frequencies[np.argmax(power)]),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", type=Path, required=True, help="Vehicle-timed NPZ from the rough-run DataFlash study")
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    with np.load(args.traces, allow_pickle=False) as data:
        streams = {key: data[key] for key in data.files}
    for key, columns in {
        "gyro": 4, "servo": 2, "esc": 3, "pid": 10, "observer": 4, "attitude_error": 3,
    }.items():
        a = streams[key]
        if (
            a.ndim != 2 or a.shape[1] < columns or len(a) < 10
            or not np.isfinite(a).all() or np.any(np.diff(a[:, 0]) <= 0)
        ):
            raise ValueError(f"Invalid or non-monotonic {key} stream")
    if np.any((streams["servo"][:, 1] < 1000) | (streams["servo"][:, 1] > 2000)):
        raise ValueError("This study requires the captured linear 1000..2000 us servo-9 map")
    if np.any(streams["esc"][:, 2] < 0):
        raise ValueError("Negative ESC RPM is not supported by this one-way motor model")
    params = {
        row["name"]: float(row["value"])
        for row in json.loads((args.experiment / "parameters.json").read_text(encoding="utf-8"))["parameters"]
    }
    script = args.experiment / "scripts" / "rawes.lua"
    start = max(streams[key][0, 0] for key in ["gyro", "servo", "esc"])
    end = min(streams[key][-1, 0] for key in ["gyro", "servo", "esc"])
    split = (start + end) / 2
    dt = 1 / params["SCHED_LOOP_RATE"]
    train = segments(streams["servo"], streams["esc"], start, split, dt)
    holdout = segments(streams["servo"], streams["esc"], split, end, dt)
    replay = controller_replay(streams, params)
    print("CONTROLLER_REPLAY", json.dumps(replay), flush=True)
    model, fit = fit_motor(train)
    kinematics = fit_kinematics(streams, start, split)
    seed = float(streams["observer"][0, 1])
    traces, summaries = {}, {}
    for name, motor, fixed, extra_filter, heading_seed in [
        ("autonomous", model, False, False, 0),
        ("no_command_delay", replace(model, delay_s=0), False, False, 0),
        ("fixed_trim", model, True, False, 0),
        ("extra_gyro_filter", model, False, True, 0),
        ("initial_heading_12deg", model, False, False, 12),
    ]:
        trace = simulate(
            motor, params, captured_observer(script, params, seed),
            rpm_balance=kinematics["rpm_balance"],
            yaw_deg_s_per_rpm=kinematics["yaw_deg_s_per_rpm"], trim_seed=seed,
            fixed_trim=fixed, extra_gyro_filter=extra_filter,
            initial=YawInitialState(heading_deg=heading_seed),
        )
        traces[name] = trace
        summaries[name] = metrics(trace[trace[:, 0] >= 10])
    report = {
        "warning": "Offline empirical hypothesis, not a validated physical twin or tuning recommendation.",
        "experiment": args.experiment.name,
        "captured_script_sha256": hashlib.sha256(script.read_bytes()).hexdigest(),
        "controller_replay": replay, "motor": asdict(model), "fit": fit,
        "kinematics": kinematics,
        "fit_window_boot_s": [start, split], "holdout_window_boot_s": [split, end],
        "motor_fit_RMS_rpm": float(np.sqrt(np.mean(motor_residuals(model, train)**2))),
        "motor_holdout_RMS_rpm": float(np.sqrt(np.mean(motor_residuals(model, holdout)**2))),
        "observed_training": observed_metrics(streams, start, split),
        "observed_holdout": observed_metrics(streams, split, end),
        "simulations": summaries,
        "assumptions": [
            "Scalar body-Z arduloop heading sqrt-controller with captured gains/acceleration limit, not full quaternion Guided control; roll/pitch motion neglected.",
            "Captured arduloop yaw PID gains/filters and previous-tick lower/upper DDFP saturation; completed runup.",
            "Captured Lua yaw_trim_step at 100 Hz, seeded once; linear DDFP mapping with 1000..2000 us.",
            "Empirical RPM target scale*u**exponent; different drive/coast time constants and command delay.",
            "RPM scale is a local fitted curve, not a measured full-throttle speed; no voltage/current evidence.",
            "Fixed effective rotor balance and empirical RPM/measured-gyro gain. Main model treats this as the effective logged-signal path, without stacking another gyro filter.",
            "The extra_gyro_filter sensitivity adds a second-order captured gyro cutoff; physical motor and sensor lag cannot be separated from these closed-loop records.",
            "Main autonomous run starts on target with balanced RPM and captured trim, then integrates its own motion; initial_heading_12deg tests initial-condition sensitivity.",
            "No periodic forcing, recorded gyro, recorded motor command, or recorded target is fed to autonomous runs.",
            "Motor/kinematic fits use only the first half; holdout uses the second half without refitting.",
            "Command-driven checks restart at measured RPM per continuous segment; these are not autonomous forecasts.",
            "Robust soft-L1 fit retains but downweights large ESC RPM spikes; all-sample RMS is also reported.",
        ],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    np.savez_compressed(args.output / "simulations.npz", **traces)
    plt.switch_backend("Agg")
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True, constrained_layout=True)
    simulated = traces["autonomous"]
    for axis, key, column_index, scale, label in [
        (axes[0], "gyro", 3, 1, "Yaw rate (deg/s)"),
        (axes[1], "servo", 1, 0.001, "Motor command"),
        (axes[2], "esc", 2, 1, "Motor RPM"),
        (axes[3], "attitude_error", 2, -1, "Heading error (deg)"),
    ]:
        recorded = streams[key]
        use = (recorded[:, 0] >= split) & (recorded[:, 0] < split + 3)
        time = recorded[use, 0] - split
        value = recorded[use, column_index] * scale
        if key == "servo":
            value = value - 1
        gaps = np.flatnonzero(np.diff(time) > (0.03 if key != "esc" else 0.05)) + 1
        axis.plot(np.insert(time, gaps, np.nan), np.insert(value, gaps, np.nan), label="Measured holdout", alpha=0.8)
        sim_column = {"gyro": 1, "servo": 2, "esc": 4, "attitude_error": 5}[key]
        use = (simulated[:, 0] >= 15) & (simulated[:, 0] < 18)
        axis.plot(simulated[use, 0] - 15, simulated[use, sim_column], label="Autonomous model", alpha=0.8)
        axis.set_ylabel(label)
        axis.grid(alpha=0.2)
        axis.legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("Seconds within independently selected sections; phase is not matched")
    image = io.StringIO()
    fig.savefig(image, format="svg")
    plt.close(fig)
    rows = "".join(
        f"<tr><td>{name}</td><td>{value['yaw_std_deg_s']:.2f}</td>"
        f"<td>{value['off_fraction'] * 100:.1f}%</td><td>{value['peak_hz']:.2f}</td>"
        f"<td>{value['rpm_mean']:.1f}</td><td>{value['heading_mean_deg']:.2f}</td></tr>"
        for name, value in {"observed holdout": report["observed_holdout"], **summaries}.items()
    )
    html = (
        '<!doctype html><meta charset="utf-8"><title>Unforced arduloop yaw reproduction</title>'
        '<style>body{font:15px system-ui;max-width:1250px;margin:24px auto}svg{width:100%;height:auto}'
        'td,th{padding:8px;border-bottom:1px solid #ccc;text-align:left}</style>'
        '<h1>Unforced arduloop yaw reproduction</h1>'
        '<p>Empirical motor dynamics are fitted on the first half and checked on the second half. '
        'Autonomous simulations use captured gains and observer code, but no measured waveform '
        'or periodic excitation. This is a hypothesis model, not hardware identification or tuning advice.</p>'
        f'<p>Controller replay P correlation: {replay["P_correlation"]:.5f}; '
        f'P RMS error: {replay["P_RMS_error"] * 100:.3f} percentage points. '
        f'Motor-fit RMS error: {report["motor_fit_RMS_rpm"]:.1f} RPM; '
        f'held-out RMS error: {report["motor_holdout_RMS_rpm"]:.1f} RPM '
        f'(observed RPM standard deviation: {report["observed_holdout"]["rpm_std"]:.1f}). '
        '<b>The remaining amplitude, frequency and pointing-bias differences are material: '
        'this reproduces a qualitative mechanism, not the complete measured waveform.</b></p>'
        '<table><tr><th>Case</th><th>Yaw std (deg/s)</th><th>Off</th><th>Peak Hz*</th>'
        '<th>Mean RPM</th><th>Heading bias deg</th></tr>' + rows + '</table>'
        '<p>*Observed peaks use irregular-sample Lomb spectra; simulation peaks use 4-second Welch blocks. '
        'The nearly stationary no-delay case has no meaningful oscillation despite a numerical peak.</p>'
        f'<p>Effective fitted response: drive time constant {model.drive_tau_s * 1000:.1f} ms, '
        f'coast time constant {model.coast_tau_s * 1000:.1f} ms, '
        f'command-path delay {model.delay_s * 1000:.1f} ms. These are aggregate empirical '
        'parameters, not separately measured ESC, mechanical, sensor or radio delays.</p>'
        + image.getvalue()[image.getvalue().index("<svg"):]
        + '<h2>Assumptions and limitations</h2><ul>'
        + "".join(f"<li>{item}</li>" for item in report["assumptions"]) + '</ul>'
        '<p>Full fit, replay errors and ablations are in result.json beside this report.</p>'
    )
    (args.output / "report.html").write_text(html, encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "fit"}, indent=2), flush=True)


if __name__ == "__main__":
    main()
