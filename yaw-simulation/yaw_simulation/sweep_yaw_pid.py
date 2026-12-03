"""Offline PID/filter sensitivity on the closest saved non-clipping motor model."""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from yaw_simulation.reproduce_yaw_motor import Array, YawInitialState, captured_observer, simulate
from yaw_simulation.reproduce_yaw_ringdown import LocalMotor


@dataclass(frozen=True)
class GainCase:
    name: str
    family: str
    changes: dict[str, float]


def select_motor(report: dict) -> tuple[str, dict[str, float]]:
    observed = np.asarray(report["measured_mode_first_10s"]["band_RMS_per_second"][5:], dtype=float)
    if len(observed) != 5 or not np.isfinite(observed).all() or np.linalg.norm(observed) == 0:
        raise ValueError("Missing previously held-out envelope for model selection")
    scores = {}
    for name in report["models"]:
        predicted = np.asarray(report["simulations"][name]["mode_first_10s"]["band_RMS_per_second"][5:], dtype=float)
        if predicted.shape != observed.shape or not np.isfinite(predicted).all():
            raise ValueError(f"Invalid saved envelope for {name}")
        scores[name] = float(np.linalg.norm(predicted - observed) / np.linalg.norm(observed))
    return min(scores, key=lambda name: scores[name]), scores


def settling_time(time: Array, error: Array, band: float, confirmation_s: float = 1) -> float | None:
    """First in-band sample after the last violation, with confirmation to EOF."""
    if (
        time.shape != error.shape or len(time) < 2 or not np.isfinite(time).all()
        or not np.isfinite(error).all() or np.any(np.diff(time) <= 0) or band <= 0
    ):
        raise ValueError("Invalid settling-time input")
    outside = np.flatnonzero(np.abs(error) > band)
    index = int(outside[-1] + 1) if len(outside) else 0
    if index >= len(time) or time[-1] - time[index] < confirmation_s:
        return None
    return float(time[index] - time[0])


def response_stats(trace: Array, command_range: tuple[float, float]) -> dict:
    if trace.ndim != 2 or trace.shape[1] != 9 or not np.isfinite(trace).all():
        raise ValueError("Invalid simulation trace")
    tail = trace[trace[:, 0] >= 5]
    if len(tail) < 100:
        raise ValueError("Insufficient steady-tail coverage")
    return {
        "rate_settle_1deg_s_s": settling_time(trace[:, 0], trace[:, 1], 1),
        "heading_settle_0_2deg_s": settling_time(trace[:, 0], trace[:, 5], 0.2),
        "tail_yaw_RMS_deg_s": float(np.sqrt(np.mean(tail[:, 1]**2))),
        "tail_heading_RMS_deg": float(np.sqrt(np.mean(tail[:, 5]**2))),
        "peak_abs_rate_deg_s": float(np.abs(trace[:, 1]).max()),
        "minimum_command": float(trace[:, 2].min()),
        "maximum_command": float(trace[:, 2].max()),
        "off_fraction": float(np.mean(trace[:, 2] <= 0)),
        "outside_fitted_command_range_fraction": float(np.mean(
            (trace[:, 2] < command_range[0]) | (trace[:, 2] > command_range[1]))),
        "tail_command_tick_RMS_pp": float(np.sqrt(np.mean(np.diff(tail[:, 2])**2)) * 100),
    }


def gain_cases(params: dict[str, float]) -> list[GainCase]:
    result = [GainCase("baseline", "baseline", {})]
    for percent in [50, 60, 70, 75, 80, 85, 90, 95, 105]:
        result.append(GainCase(f"p-{percent}", "P", {"ATC_RAT_YAW_P": params["ATC_RAT_YAW_P"] * percent / 100}))
    for factor in [0, 0.25, 0.5, 2]:
        result.append(GainCase(f"i-{factor:g}", "I", {"ATC_RAT_YAW_I": params["ATC_RAT_YAW_I"] * factor}))
    for percent in [100, 90, 80]:
        for derivative in [0.0001, 0.00025, 0.0005, 0.001, 0.002]:
            for cutoff in [5, 10, 20, 30, 40]:
                result.append(GainCase(
                    f"p-{percent}-d-{derivative:g}-df-{cutoff}",
                    "D" if percent == 100 else "P+D",
                    {"ATC_RAT_YAW_P": params["ATC_RAT_YAW_P"] * percent / 100,
                     "ATC_RAT_YAW_D": derivative, "ATC_RAT_YAW_FLTD": cutoff},
                ))
    for cutoff in [8, 10, 15, 25, 30, 40, 60]:
        result.append(GainCase(f"ef-{cutoff}", "FLTE", {"ATC_RAT_YAW_FLTE": cutoff}))
    return result


def notch_cases(params: dict[str, float]) -> list[GainCase]:
    result = [
        GainCase("baseline", "baseline", {}),
        GainCase("p-90", "P", {"ATC_RAT_YAW_P": params["ATC_RAT_YAW_P"] * 0.9}),
        GainCase("p-80", "P", {"ATC_RAT_YAW_P": params["ATC_RAT_YAW_P"] * 0.8}),
    ]
    for center in [7, 8, 8.8, 9.5, 10, 11, 12]:
        for quality in [1, 2, 4, 8]:
            for attenuation in [5, 10, 20, 30]:
                result.append(GainCase(
                    f"nef-{center:g}-q-{quality}-a-{attenuation}", "NEF",
                    {"ATC_RAT_YAW_NEF": 1, "FILT1_TYPE": 1,
                     "FILT1_NOTCH_FREQ": center, "FILT1_NOTCH_Q": quality,
                     "FILT1_NOTCH_ATT": attenuation},
                ))
    return result


def quiet_within_model(stats: dict) -> bool:
    settling = stats["rate_settle_1deg_s_s"]
    return (
        settling is not None and settling <= 2
        and stats["tail_heading_RMS_deg"] < 0.2
        and stats["outside_fitted_command_range_fraction"] == 0
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-result", type=Path, required=True)
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--sweep", choices=["pid", "notch"], default="pid")
    args = parser.parse_args()
    source = json.loads(args.model_result.read_text(encoding="utf-8"))
    selected, scores = select_motor(source)
    motor = LocalMotor(**source["models"][selected])
    params = {r["name"]: float(r["value"]) for r in json.loads(
        (args.experiment / "parameters.json").read_text(encoding="utf-8"))["parameters"]}
    script = args.experiment / "scripts" / "rawes.lua"
    if hashlib.sha256(script.read_bytes()).hexdigest() != source["script_sha256"]:
        raise ValueError("Captured Lua differs from the calibrated motor study")
    initial = YawInitialState(**source["initial_state"])
    seed, ramp = source["trim_seed"], source["load_ramp_command_per_s"]
    coupling = source["kinematics"]["yaw_deg_s_per_rpm"]
    command_range = (source["training_command_range"][0], source["training_command_range"][1])
    duration = 10
    cases = gain_cases(params) if args.sweep == "pid" else notch_cases(params)
    all_traces = {}
    results = []

    def run(
        case: GainCase, response: LocalMotor = motor, *,
        heading_test: bool = False, noise: Array | None = None,
    ) -> Array:
        gains = params | case.changes
        start = YawInitialState(heading_deg=2, command=response.equilibrium_command,
                                filtered_error_rad_s=0) if heading_test else initial
        trim = response.equilibrium_command if heading_test else seed
        return simulate(
            response, gains, captured_observer(script, gains, trim),
            rpm_balance=response.balance_rpm, yaw_deg_s_per_rpm=coupling, trim_seed=trim,
            initial=start, load_ramp_per_s=ramp, duration_s=duration, gyro_noise_deg_s=noise,
        )

    for case in cases:
        trace = run(case)
        summary = response_stats(trace, command_range)
        row = asdict(case) | {"response": summary}
        if args.sweep == "notch":
            row["other_saved_models"] = {
                name: response_stats(run(case, LocalMotor(**data)), command_range)
                for name, data in source["models"].items() if name != selected
            }
        results.append(row)
        all_traces[case.name] = trace
    by_name = {r["name"]: r for r in results}
    shortlist = [cases[0]]
    qualifying_notch_count = 0
    if args.sweep == "pid":
        shortlist.append(next(c for c in cases if c.name == "i-0"))
    for family in (["P", "D", "FLTE", "P+D"] if args.sweep == "pid" else []):
        eligible = [c for c in cases if c.family == family and quiet_within_model(by_name[c.name]["response"])]
        if eligible:
            if family == "P":
                chosen = max(eligible, key=lambda c: c.changes["ATC_RAT_YAW_P"])
            elif family == "FLTE":
                chosen = min(eligible, key=lambda c: abs(math.log(c.changes["ATC_RAT_YAW_FLTE"] / params["ATC_RAT_YAW_FLTE"])))
            else:
                chosen = min(eligible, key=lambda c: (
                    by_name[c.name]["response"]["rate_settle_1deg_s_s"],
                    c.changes["ATC_RAT_YAW_D"],
                ))
            shortlist.append(chosen)
    for name in (["p-95", "p-80"] if args.sweep == "pid" else ["p-90", "p-80"]):
        case = next(c for c in cases if c.name == name)
        if case not in shortlist:
            shortlist.append(case)
    derivative_comparators = [
        c for c in cases if c.family == "D"
        and by_name[c.name]["response"]["rate_settle_1deg_s_s"] is not None
        and by_name[c.name]["response"]["outside_fitted_command_range_fraction"] == 0
    ]
    if derivative_comparators:
        best_derivative = min(
            derivative_comparators, key=lambda c: by_name[c.name]["response"]["rate_settle_1deg_s_s"])
        if best_derivative not in shortlist:
            shortlist.append(best_derivative)
    if args.sweep == "pid":
        shortlist.append(next(c for c in cases if c.name == "p-100-d-0.0005-df-10"))
    else:
        model_stats = {
            c.name: [by_name[c.name]["response"], *by_name[c.name]["other_saved_models"].values()]
            for c in cases
        }
        eligible = [
            c for c in cases if c.family == "NEF"
            and all(quiet_within_model(s) for s in model_stats[c.name])
        ]
        qualifying_notch_count = len(eligible)
        worst_time = {
            c.name: max(
                s["rate_settle_1deg_s_s"] if s["rate_settle_1deg_s_s"] is not None else math.inf
                for s in model_stats[c.name]
            ) for c in cases
        }
        for group, weakest in [
            (eligible, False), (eligible, True),
            ([c for c in eligible if c.changes["FILT1_NOTCH_FREQ"] >= 10], False),
        ]:
            if group:
                chosen = min(group, key=lambda c: (
                    c.changes["FILT1_NOTCH_ATT"] if weakest else worst_time[c.name],
                    worst_time[c.name],
                ))
                if chosen not in shortlist:
                    shortlist.append(chosen)
        settled = [
            c for c in cases if c.family == "NEF" and math.isfinite(worst_time[c.name])
            and all(s["outside_fitted_command_range_fraction"] == 0 for s in model_stats[c.name])
        ]
        for comparator in sorted(settled, key=lambda c: worst_time[c.name])[:2]:
            if comparator not in shortlist:
                shortlist.append(comparator)
        documented_settled = [c for c in settled if c.changes["FILT1_NOTCH_FREQ"] >= 10]
        if documented_settled:
            comparator = min(documented_settled, key=lambda c: worst_time[c.name])
            if comparator not in shortlist:
                shortlist.append(comparator)
        for name in ["nef-8.8-q-1-a-5", "nef-8.8-q-4-a-20"]:
            comparator = next(c for c in cases if c.name == name)
            if comparator not in shortlist:
                shortlist.append(comparator)
        print("ALL_MODEL_QUIET_NOTCH_CASES", qualifying_notch_count)
    noise = np.random.default_rng(42).normal(0, 0.2, round(duration * params["SCHED_LOOP_RATE"]))
    validation, saved = {}, {}
    for case in shortlist:
        step, noisy = run(case, heading_test=True), run(case, noise=noise)
        alternatives = by_name[case.name]["other_saved_models"] if args.sweep == "notch" else {
            name: response_stats(run(case, LocalMotor(**data)), command_range)
            for name, data in source["models"].items() if name != selected
        }
        validation[case.name] = {
            "heading_offset_2deg": response_stats(step, command_range),
            "synthetic_gyro_noise_0_2deg_s_RMS": response_stats(noisy, command_range),
            "other_saved_models": alternatives,
        }
        saved[f"{case.name}_ringdown"] = all_traces[case.name]
        saved[f"{case.name}_heading"] = step
        saved[f"{case.name}_noise"] = noisy
    report = {
        "selected_model": selected, "model": asdict(motor),
        "selection_normalized_heldout_envelope_RMS_error": scores,
        "baseline_PID": {k: params[k] for k in [
            "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D", "ATC_RAT_YAW_FLTE", "ATC_RAT_YAW_FLTD"]},
        "model_source": str(args.model_result.resolve()), "script_sha256": source["script_sha256"],
        "duration_s": duration, "sweep": args.sweep, "sweep_count": len(cases), "cases": results,
        "shortlist": [c.name for c in shortlist], "validation": validation,
        "criteria": ([
            "Quiet: every remaining native-rate yaw sample within +/-1 deg/s, with >=1 s confirmation; quiet-by-2s used to form the shortlist.",
            "Full 5..10 s yaw RMS (not just the original 8..9 Hz band) and tail heading RMS are reported.",
            "Qualifying tuning candidates require zero time outside the fitted command range and tail heading RMS <0.2 deg; baseline and comparison rows need not meet these gates.",
            "P shortlist is the smallest tested reduction that qualifies; FLTE is the smallest qualifying multiplicative departure.",
            "D and P+D shortlists minimize settling time, then D; these are illustrative sensitivities, not a noise-optimized recommendation.",
            "The 5% and 20% P reductions and best non-extrapolating D-only result are included as comparators even when not quiet by two seconds.",
        ] if args.sweep == "pid" else [
            "All NEF cases retain captured P/I/D, low-pass settings, plant and Lua observer. P-only rows are comparison controls.",
            "All notch cases are evaluated on all three saved motors before selection.",
            "Qualifying notches stay within +/-1 deg/s after two seconds, with >=1 s confirmation, tail heading RMS <0.2 deg and zero fitted-command-range excursions on every motor.",
            "Selected notches include fastest worst-motor settling, weakest qualifying attenuation, and fastest qualifying center >=10 Hz when available.",
            "The 8.8 Hz / Q1 / 5 dB and Q4 / 20 dB rows explicitly compare shallow/broad and deep/narrow on-frequency notches.",
            "The two fastest all-motor settled, non-extrapolating notches are also comparison rows even when they miss the strict two-second gate.",
            "The fastest all-motor settled center >=10 Hz is also a comparison row even when slower than two seconds.",
            f"Strict all-motor quiet-by-two-seconds notch count: {qualifying_notch_count}.",
            "Shortlisted settings also receive separate two-degree heading-recovery and synthetic gyro-noise checks.",
        ]),
        "limits": [
            "Closest means lowest envelope error on the PREVIOUS held-out 5..10 s. That data is now model-selection data, not a fresh validation set.",
            "Motor, learned trim observer, outer heading law, load ramp and initial physical/filter state are fixed throughout the gain sweep.",
            "The original model has material RPM-prediction and waveform errors. Results cannot establish safe or optimal real-hardware gains.",
            "Synthetic white gyro noise is an explicitly chosen 0.2 deg/s RMS stress, seed 42, not an identified sensor-noise model.",
            "No additional gyro filtering is stacked onto the fitted effective plant; this study changes only rate-controller settings.",
            "New notch delay states are primed from the initial PID error, not reconstructed historical notch states; short settling times depend on initialization.",
            "Copter 4.7.1 does not enforce the documented 10 Hz FILTn_NOTCH_FREQ minimum in its parameter-write or notch-setup paths. These remain unvalidated simulation settings, not hardware tuning recommendations.",
            "Extrapolating/clipping cases are flagged, not accepted as physical amplitude predictions.",
            "No hardware connection, parameter write, deployment or motor operation is performed.",
        ],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    np.savez_compressed(args.output / "traces.npz", **saved)
    plt.switch_backend("Agg")
    fig, axes = plt.subplots(
        4 if args.sweep == "notch" else 3, 1,
        figsize=(13, 13 if args.sweep == "notch" else 10), constrained_layout=True,
    )
    plotted = [
        c for c in shortlist if c.family in ["baseline", "P", "P+D"]
        or (c.family == "NEF" and by_name[c.name]["response"]["outside_fitted_command_range_fraction"] == 0)
        or (c.family == "D" and by_name[c.name]["response"]["outside_fitted_command_range_fraction"] == 0)
    ]
    for case in plotted:
        trace = saved[f"{case.name}_ringdown"]
        axes[0].plot(trace[:, 0], trace[:, 1], label=case.name)
        axes[1].plot(trace[:, 0], trace[:, 2] * 100, label=case.name)
        step = saved[f"{case.name}_heading"]
        axes[2].plot(step[:, 0], step[:, 5], label=case.name)
    axes[0].set_ylabel("Yaw rate (deg/s)")
    axes[0].axhspan(-1, 1, alpha=0.15, color="green")
    axes[1].set_ylabel("Motor command (%)")
    axes[2].set_ylabel("2-deg offset recovery (deg)")
    axes[2].axhspan(-0.2, 0.2, alpha=0.15, color="green")
    axes[2].set_xlabel("Simulation seconds; motor and observer unchanged")
    if args.sweep == "notch":
        for case in shortlist:
            if by_name[case.name]["response"]["outside_fitted_command_range_fraction"] == 0:
                continue
            trace = saved[f"{case.name}_ringdown"]
            axes[3].plot(trace[:, 0], trace[:, 1], label=case.name)
            outside = np.flatnonzero((trace[:, 2] < command_range[0]) | (trace[:, 2] > command_range[1]))
            axes[3].axvline(trace[outside[0], 0], color="red", linestyle="--", label="First model-range exit")
        axes[3].set_ylabel("Rejected notch yaw (deg/s)")
        axes[3].set_title("Extrapolating case: late amplitudes are not physical predictions")
        axes[3].set_xlabel("Simulation seconds")
    for axis in axes:
        axis.set_xlim(0, 3)
        axis.grid(alpha=0.2)
        axis.legend(fontsize=8, loc="upper right")
    image = io.StringIO()
    fig.savefig(image, format="svg")
    plt.close(fig)

    def table_row(case: GainCase) -> str:
        gains = params | case.changes
        r = by_name[case.name]["response"]
        settle = r["rate_settle_1deg_s_s"]
        v = validation.get(case.name)
        heading = v["heading_offset_2deg"]["heading_settle_0_2deg_s"] if v is not None else None
        noise_rms = v["synthetic_gyro_noise_0_2deg_s_RMS"]["tail_yaw_RMS_deg_s"] if v is not None else None
        alternative_label = "not tested"
        notch_cell = ""
        if args.sweep == "notch":
            notch_label = (
                f'{gains["FILT1_NOTCH_FREQ"]:g}/{gains["FILT1_NOTCH_Q"]:g}/{gains["FILT1_NOTCH_ATT"]:g}'
                if gains.get("ATC_RAT_YAW_NEF", 0) != 0 else "off"
            )
            notch_cell = f"<td>{notch_label}</td>"
        if v is not None:
            alternatives = list(v["other_saved_models"].values())
            times = [a["rate_settle_1deg_s_s"] for a in alternatives]
            if any(a["outside_fitted_command_range_fraction"] > 0 for a in alternatives):
                alternative_label = "extrapolates"
            elif any(t is None for t in times):
                alternative_label = "not settled"
            else:
                alternative_label = f"{max(float(t) for t in times):.2f}"
        return (
            f'<tr><td>{case.name}</td><td>{gains["ATC_RAT_YAW_P"]:.3g}</td>'
            f'<td>{gains["ATC_RAT_YAW_I"]:.3g}</td><td>{gains["ATC_RAT_YAW_D"]:.3g}</td>'
            f'<td>{gains["ATC_RAT_YAW_FLTE"]:g}/{gains["ATC_RAT_YAW_FLTD"]:g}</td>'
            + notch_cell
            + f'<td>{f"{settle:.2f}" if settle is not None else ">9"}</td>'
            f'<td>{r["tail_yaw_RMS_deg_s"]:.3f}</td>'
            f'<td>{f"{heading:.2f}" if heading is not None else "not settled/tested"}</td>'
            f'<td>{f"{noise_rms:.3f}" if noise_rms is not None else "not tested"}</td>'
            f'<td>{r["outside_fitted_command_range_fraction"] * 100:.1f}%</td>'
            f'<td>{alternative_label}</td></tr>'
        )

    header = (
        '<tr><th>Case</th><th>P</th><th>I</th><th>D</th><th>FLTE/FLTD Hz</th>'
        + ('<th>Error notch Hz/Q/dB</th>' if args.sweep == "notch" else '')
        + '<th>Quiet at s</th><th>5..10s yaw RMS deg/s</th><th>2-deg recovery s</th>'
        '<th>Noisy yaw RMS deg/s</th><th>Outside model range</th><th>Other motors: worst quiet s</th></tr>'
    )
    (args.output / "report.html").write_text(
        '<!doctype html><meta charset="utf-8"><title>Offline yaw PID sweep</title>'
        '<style>body{font:15px system-ui;max-width:1400px;margin:24px auto}svg{width:100%;height:auto}'
        'td,th{padding:7px;border-bottom:1px solid #ccc;text-align:left}</style>'
        f'<h1>Offline yaw PID sweep: {selected}</h1>'
        f'<p>{len(cases)} cases, with motor and captured Lua trim observer fixed. '
        '<b>Simulation sensitivities only: no hardware gains were changed.</b></p>'
        f'<p>Selected local motor: {motor.tau_s * 1000:.0f} ms time constant, '
        f'{motor.delay_s * 1000:.1f} ms effective command delay.</p>'
        '<table>' + header + "".join(table_row(c) for c in shortlist) + '</table>'
        + image.getvalue()[image.getvalue().index("<svg"):]
        + '<details><summary>All sweep cases</summary><table>' + header
        + "".join(table_row(c) for c in cases) + '</table></details>'
        + '<h2>Criteria</h2><ul>' + "".join(f"<li>{x}</li>" for x in report["criteria"])
        + '</ul><h2>Limitations</h2><ul>' + "".join(f"<li>{x}</li>" for x in report["limits"])
        + '</ul>', encoding="utf-8",
    )
    print("MODEL", selected, json.dumps(asdict(motor)), "SCORES", json.dumps(scores))
    print("SWEEP_CASES", len(cases), "SHORTLIST", report["shortlist"])
    for name in report["shortlist"]:
        print("CASE", name, json.dumps(by_name[name]), "VALIDATION", json.dumps(validation[name]))
    print("REPORT", args.output / "report.html")


if __name__ == "__main__":
    main()
