"""Fit the non-clipping yaw ring-down with a local motor and an independent arduloop.

Input is the vehicle-clock NPZ from the measured non-clipped PID study. Required
arrays: gyro [t,roll,pitch,yaw deg/s], servo [t,PWM9], esc [t,RPM,RawRPM],
observer [t,trim,...], actual_q/target_q [t,w,x,y,z], and
pid_matched [t,target rad/s,actual rad/s,P,I,D,FF].
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy import optimize, signal
from scipy.spatial.transform import Rotation

from yaw_simulation.reproduce_yaw_motor import (
    Array,
    Segment,
    YawInitialState,
    captured_observer,
    driven_motor,
    fit_kinematics,
    metrics,
    simulate,
)


@dataclass(frozen=True)
class LocalMotor:
    balance_rpm: float
    gain_rpm_per_command: float
    equilibrium_command: float
    tau_s: float
    delay_s: float

    def advance(self, rpm: float, command: float, dt: float) -> float:
        target = max(0, self.balance_rpm + self.gain_rpm_per_command * (command - self.equilibrium_command))
        return rpm + -math.expm1(-dt / self.tau_s) * (target - rpm)


def mode_features(time: Array, yaw: Array, sample_hz: float) -> dict:
    """Measure a broad-band fundamental envelope, not individual peak phases."""
    filtered = signal.sosfiltfilt(
        signal.butter(3, [3, 13], btype="bandpass", fs=sample_hz, output="sos"), yaw)
    analytic = np.asarray(signal.hilbert(filtered), dtype=np.complex128)
    envelope = np.abs(analytic)
    phase = np.unwrap(np.angle(analytic))
    use = (time > time[0] + 0.5) & (time < time[-1] - 0.5)
    if np.count_nonzero(use) < 100:
        raise ValueError("Insufficient duration for ring-down features")
    slope = np.polyfit(time[use] - time[0], phase[use], 1, w=envelope[use])[0]
    blocks = [
        float(filtered[(time >= time[0] + i) & (time < time[0] + i + 1)].std())
        for i in range(math.floor(time[-1] - time[0] + 1 / sample_hz))
    ]
    if len(blocks) < 3 or min(blocks) <= 0:
        raise ValueError("Missing or stationary ring-down blocks")
    decay = -float(np.polyfit(np.arange(len(blocks)) + 0.5, np.log(blocks), 1)[0])
    return {"frequency_hz": float(slope / math.tau), "band_RMS_per_second": blocks,
            "envelope_decay_per_s": decay}


def fit_ringdown(
    params: dict[str, float], script: Path, initial: YawInitialState, seed: float,
    balance_rpm: float, coupling: float, equilibrium: float, ramp: float,
    observed: dict, tau_s: float,
) -> tuple[LocalMotor, Array, dict]:
    fs = params["SCHED_LOOP_RATE"]
    target_rms = np.asarray(observed["band_RMS_per_second"])

    def run(x: Array, duration: float) -> tuple[LocalMotor, Array]:
        motor = LocalMotor(balance_rpm, float(x[0]) / coupling, equilibrium, tau_s, float(x[1]))
        trace = simulate(
            motor, params, captured_observer(script, params, seed),
            rpm_balance=balance_rpm, yaw_deg_s_per_rpm=coupling, trim_seed=seed,
            initial=initial, load_ramp_per_s=ramp, duration_s=duration,
        )
        return motor, trace

    def residual(x: Array) -> Array:
        _, trace = run(x, 5)
        found = mode_features(trace[:, 0], trace[:, 1], fs)
        return np.r_[
            (found["frequency_hz"] - observed["frequency_hz"]) / 0.25,
            (np.log(found["band_RMS_per_second"]) - np.log(target_rms)) / 0.25,
        ]

    candidates = []
    for gain_scale, delay in [(1.0, 0.022), (1.15, 0.028)]:
        base_gain = 1500 * math.sqrt(1 + (math.tau * 9 * tau_s)**2) / math.sqrt(1 + (math.tau * 9 * 0.05)**2)
        solution = optimize.least_squares(
            residual, [base_gain * gain_scale, delay],
            bounds=([200, 0.005], [5000, 0.06]), max_nfev=70, diff_step=1e-4,
        )
        if not solution.success:
            raise RuntimeError(f"Ring-down calibration failed: {solution.message}")
        candidates.append(solution)
    candidates.sort(key=lambda s: s.cost)
    best = candidates[0]
    motor, trace = run(best.x, 15)
    return motor, trace, {
        "feature_cost": float(best.cost), "active_bounds": best.active_mask.tolist(),
        "candidates": [{"cost": float(s.cost), "gain_deg_s_per_command": float(s.x[0]),
                        "delay_s": float(s.x[1]), "evaluations": s.nfev} for s in candidates],
        "fitted_to": "First 5 s: broad 3..13 Hz frequency and one-second RMS envelopes; not exact waveform phase.",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", type=Path, required=True)
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    with np.load(args.traces, allow_pickle=False) as data:
        a = {key: data[key] for key in data.files}
    for key, columns in {"gyro": 4, "servo": 2, "esc": 3, "observer": 2, "actual_q": 5,
                         "target_q": 5, "pid_matched": 7}.items():
        values = a[key]
        if len(values) < 20 or values.shape[1] < columns or not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) <= 0):
            raise ValueError(f"Invalid {key} stream")
    if np.max(np.diff(a["gyro"][:, 0])) > 0.015 or np.max(np.diff(a["servo"][:, 0])) > 0.015:
        raise ValueError("Selected section has gaps incompatible with the ring-down calibration")
    if np.min(a["servo"][:, 1]) <= 1000 or np.max(a["servo"][:, 1]) >= 2000:
        raise ValueError("Local powered model requires a non-clipping section")
    params = {r["name"]: float(r["value"]) for r in json.loads(
        (args.experiment / "parameters.json").read_text(encoding="utf-8"))["parameters"]}
    required_map = {
        "H_TAIL_TYPE": 3, "H_COL2YAW": 0, "SERVO9_MIN": 1000, "SERVO9_MAX": 2000,
        "SERVO9_REVERSED": 0, "H_DDFP_THST_EXPO": 0, "H_DDFP_SPIN_MIN": 0,
        "H_DDFP_SPIN_MAX": 1, "H_DDFP_BAT_V_MAX": 0,
    }
    if any(params[key] != value for key, value in required_map.items()):
        raise ValueError("Captured output map is incompatible with the local linear command model")
    script = args.experiment / "scripts" / "rawes.lua"
    start = max(a["gyro"][0, 0], a["servo"][0, 0])
    fs = params["SCHED_LOOP_RATE"]
    time = np.arange(0, 10, 1 / fs)
    if start + time[-1] > min(a["gyro"][-1, 0], a["servo"][-1, 0]) + 0.005:
        raise ValueError("Ten-second section is incomplete")
    yaw = np.interp(start + time, a["gyro"][:, 0], a["gyro"][:, 3])
    command = np.interp(start + time, a["servo"][:, 0], (a["servo"][:, 1] - 1000) / 1000)
    train = time < 5
    observed_mode = mode_features(time[train], yaw[train], fs)
    kinematics = fit_kinematics(a, start, start + 5)
    coupling, balance = kinematics["yaw_deg_s_per_rpm"], kinematics["rpm_balance"]
    block_means = [float(command[(time >= i) & (time < i + 1)].mean()) for i in range(5)]
    ramp, equilibrium = map(float, np.polyfit(np.arange(5) + 0.5, block_means, 1))
    actual = Rotation.from_quat(a["actual_q"][0, [2, 3, 4, 1]])
    target = Rotation.from_quat(a["target_q"][0, [2, 3, 4, 1]])
    q = (actual.inv() * target).as_quat()
    twist = (math.degrees(2 * math.atan2(q[2], q[3])) + 180) % 360 - 180
    initial = YawInitialState(
        heading_deg=-twist, rate_deg_s=float(yaw[0]), command=float(command[0]),
        integral=float(a["pid_matched"][0, 4]),
        filtered_error_rad_s=float(a["pid_matched"][0, 3]) / params["ATC_RAT_YAW_P"],
        target_rate_deg_s=math.degrees(float(a["pid_matched"][0, 1])),
    )
    seed = float(a["observer"][0, 1])
    traces, models, calibrations = {}, {}, {}
    for tau in [0.02, 0.05, 0.08]:
        name = f"tau_{round(tau * 1000)}ms"
        motor, trace, fit = fit_ringdown(
            params, script, initial, seed, balance, coupling, equilibrium, ramp, observed_mode, tau)
        traces[name], models[name], calibrations[name] = trace, motor, fit
        print("CALIBRATED", name, json.dumps(asdict(motor)), "FEATURE_COST", fit["feature_cost"], flush=True)
    main_name = "tau_50ms"
    motor = models[main_name]
    for name, response, gains, fixed, load in [
        ("no_command_delay", replace(motor, delay_s=0), params, False, ramp),
        ("fixed_trim", motor, params, True, ramp),
        ("fixed_load", motor, params, False, 0),
        ("P_75percent", motor, params | {"ATC_RAT_YAW_P": params["ATC_RAT_YAW_P"] * 0.75}, False, ramp),
        ("D_0.0005", motor, params | {"ATC_RAT_YAW_D": 0.0005}, False, ramp),
    ]:
        traces[name] = simulate(
            response, gains, captured_observer(script, gains, seed),
            rpm_balance=balance, yaw_deg_s_per_rpm=coupling, trim_seed=seed, initial=initial,
            load_ramp_per_s=load, duration_s=15, fixed_trim=fixed,
        )
    summary = {}
    command_range = [float(command[train].min()), float(command[train].max())]
    for name, trace in traces.items():
        summary[name] = {
            "training": metrics(trace[trace[:, 0] < 5]),
            "holdout": metrics(trace[(trace[:, 0] >= 5) & (trace[:, 0] < 10)]),
            "late": metrics(trace[trace[:, 0] >= 10]),
            "mode_first_10s": mode_features(trace[:len(time), 0], trace[:len(time), 1], fs),
            "minimum_command_first_10s": float(trace[:len(time), 2].min()),
            "outside_training_command_range_fraction": float(np.mean(
                (trace[:len(time), 2] < command_range[0]) | (trace[:len(time), 2] > command_range[1]))),
        }
    replay_time = start + time
    raw_rpm = np.interp(replay_time, a["esc"][:, 0], a["esc"][:, 2])
    replay = driven_motor(motor, Segment(replay_time, command, raw_rpm), load_ramp_per_s=ramp)
    report = {
        "experiment": args.experiment.name, "script_sha256": hashlib.sha256(script.read_bytes()).hexdigest(),
        "fit_window_boot_s": [start, start + 5], "holdout_window_boot_s": [start + 5, start + 10],
        "initial_state": asdict(initial), "trim_seed": seed, "kinematics": kinematics,
        "load_equilibrium_command_at_start": equilibrium, "load_ramp_command_per_s": ramp,
        "training_command_range": command_range,
        "training_mode": observed_mode, "measured_mode_first_10s": mode_features(time, yaw, fs),
        "measured": {
            "training_yaw_std": float(yaw[train].std()), "holdout_yaw_std": float(yaw[~train].std()),
            "training_command_std": float(command[train].std()), "holdout_command_std": float(command[~train].std()),
            "training_command_mean": float(command[train].mean()), "holdout_command_mean": float(command[~train].mean()),
            "minimum_command": float(command.min()), "off_fraction": float(np.mean(command <= 0)),
        },
        "models": {name: asdict(value) for name, value in models.items()}, "calibrations": calibrations,
        "motor_command_playback": {
            "training_RPM_RMS": float(np.sqrt(np.mean((replay[train & (time > 0.25)] - raw_rpm[train & (time > 0.25)])**2))),
            "holdout_RPM_RMS": float(np.sqrt(np.mean((replay[~train] - raw_rpm[~train])**2))),
            "holdout_measured_RPM_std": float(raw_rpm[~train].std()),
        },
        "simulations": summary,
        "limits": [
            "Main 50 ms time constant is an explicit effective-response assumption, informed by the separate rough-run model; 20 and 80 ms profiles expose non-uniqueness.",
            "Gain and command-path delay are calibrated to TRAINING closed-loop modal frequency and envelope, not independently identified physical motor constants.",
            "Local affine equilibrium RPM response is valid around powered operation, not startup/coasting or arbitrary throttle. Gyro/RPM coupling includes unresolved sensing effects.",
            "A constant plus linear load-equivalent command drift is fitted from five training one-second means and extrapolated; no measured waveform, target, envelope, or periodic drive enters free runs.",
            "Captured scalar heading law, 400 Hz arduloop AC_PID, and captured Lua trim observer at 100 Hz; full quaternion coupling and exact unseen prior PID history are not modeled.",
            "Initial heading, gyro, output history value, P-filter state, I and trim are seeded once from captured snapshots. No phase alignment or forcing thereafter.",
            "Fundamental calibration uses a broad 3..13 Hz band. Raw amplitudes, held-out envelope and command-driven RPM error are reported separately; sharp harmonics may be missed.",
            "15 s simulations include 5 s beyond available observations. Gain-change cases are offline sensitivities, not hardware recommendations.",
            "Rows leaving the observed training command range extrapolate the local model; clipped D-case amplitudes are not physical predictions.",
            "The 50 ms model decays more slowly than the held-out data, misses sharp harmonics, and its command-driven RPM error exceeds held-out RPM variation. It is not a validated motor predictor.",
        ],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    np.savez_compressed(args.output / "simulations.npz", **traces)
    plt.switch_backend("Agg")
    main_trace = traces[main_name]
    fig, axes = plt.subplots(3, 1, figsize=(13, 9), constrained_layout=True)
    axes[0].plot(time, yaw, label="Measured", alpha=0.7)
    axes[0].plot(main_trace[:, 0], main_trace[:, 1], label="Independent arduloop + local motor", alpha=0.7)
    axes[0].axvline(5, color="black", linestyle="--", label="Fit / holdout boundary")
    axes[0].set_ylabel("Yaw rate (deg/s)")
    axes[1].plot(time, command * 100, label="Measured", alpha=0.7)
    axes[1].plot(main_trace[:, 0], main_trace[:, 2] * 100, label="Independent model", alpha=0.7)
    axes[1].axhline(0, color="red", linestyle=":")
    axes[1].set_ylabel("Motor command (%)")
    axes[2].plot(np.arange(10) + 0.5, report["measured_mode_first_10s"]["band_RMS_per_second"], "o-", label="Measured")
    for name in models:
        axes[2].plot(np.arange(10) + 0.5, summary[name]["mode_first_10s"]["band_RMS_per_second"], ".-", label=name)
    axes[2].set_ylabel("3..13 Hz RMS (deg/s)")
    axes[2].set_xlabel("Seconds from section start; model phase is not matched")
    for axis in axes:
        axis.grid(alpha=0.2)
        axis.legend(fontsize=8, loc="upper right")
    image = io.StringIO()
    fig.savefig(image, format="svg")
    plt.close(fig)
    rows = "".join(
        f'<tr><td>{name}</td><td>{s["training"]["yaw_std_deg_s"]:.2f}</td>'
        f'<td>{s["holdout"]["yaw_std_deg_s"]:.2f}</td>'
        f'<td>{s["mode_first_10s"]["frequency_hz"]:.2f}</td>'
        f'<td>{s["minimum_command_first_10s"] * 100:.2f}%</td>'
        f'<td>{s["holdout"]["off_fraction"] * 100:.1f}%</td>'
        f'<td>{s["outside_training_command_range_fraction"] * 100:.1f}%</td></tr>' for name, s in summary.items()
    )
    (args.output / "report.html").write_text(
        '<!doctype html><meta charset="utf-8"><title>Non-clipping arduloop ring-down model</title>'
        '<style>body{font:15px system-ui;max-width:1300px;margin:24px auto}svg{width:100%;height:auto}'
        'td,th{padding:7px;border-bottom:1px solid #ccc;text-align:left}</style>'
        '<h1>Non-clipping arduloop ring-down model</h1>'
        '<p>A local delayed first-order motor, captured arduloop gains and captured Lua observer. '
        'Only the first five seconds calibrate the mode and slow load drift. Subsequent motion and command '
        'are generated by the model: no measured waveform, sinusoid, or repeated excitation is injected. '
        '<b>This is a fitted mechanism hypothesis, not unique physical identification or a validated hardware twin.</b></p>'
        f'<p>Measured raw yaw std: training {report["measured"]["training_yaw_std"]:.2f}, '
        f'holdout {report["measured"]["holdout_yaw_std"]:.2f} deg/s. '
        f'Measured minimum command {report["measured"]["minimum_command"] * 100:.2f}%. '
        f'Command-driven held-out RPM RMS error: {report["motor_command_playback"]["holdout_RPM_RMS"]:.1f} '
        f'versus measured RPM std {report["motor_command_playback"]["holdout_measured_RPM_std"]:.1f}. '
        '<b>The remaining damping, waveform and RPM-prediction errors are material.</b></p>'
        '<table><tr><th>Case</th><th>Training yaw std</th><th>Held-out yaw std</th><th>Mode Hz</th>'
        '<th>Minimum command</th><th>Held-out off</th><th>Outside fitted command range</th></tr>' + rows + '</table>'
        '<p>Mode estimates are meaningful only when oscillation persists; stationary sensitivity cases '
        'can have arbitrary numerical frequency estimates.</p>'
        + image.getvalue()[image.getvalue().index("<svg"):]
        + '<h2>Assumptions and limitations</h2><ul>' + "".join(f"<li>{x}</li>" for x in report["limits"])
        + '</ul>', encoding="utf-8",
    )
    print("RESULT", json.dumps({"measured": report["measured"], "simulations": summary,
                               "motor_command_playback": report["motor_command_playback"]}), flush=True)


if __name__ == "__main__":
    main()
