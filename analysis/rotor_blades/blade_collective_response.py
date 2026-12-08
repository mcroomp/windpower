"""Condition per-blade side-view measurements on steady measured motor RPM.

Run with uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.blade_collective_response <experiment-directory-name>.

Collective is reconstructed from recorded servo output commands using the
captured mixer, NOT a measured mechanical blade pitch. Only active hold,
output/command agreement, observed output proximity, settled commands and
long steady-RPM intervals enter collective-response plots. All rejected rows
remain in the export. Run rotor_measurement_validation first: collective plots
also require all three threshold variants to survive within two pixels.
Camera/yaw and cyclic effects are not controlled.
"""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from analysis.rotor_blades.blade_rpm_response import BLADES
from analysis.rotor_blades.rotor_video import write_image
from analysis.rotor_blades.video_rpm_alignment import write_rows


def read_csv(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def steady_rpm_bands(seconds: list[dict]) -> list[dict]:
    observed = [(int(row["receipt_elapsed_s"]), float(row["motor_rpm_median"]))
                for row in seconds if row["motor_rpm_median"] and float(row["motor_rpm_median"]) > 100]
    if not observed:
        return []
    counts = Counter(round(rpm / 25) * 25 for _, rpm in observed)
    centers = []
    bands = []
    for mode, _ in counts.most_common():
        members = [rpm for _, rpm in observed if abs(rpm - mode) <= 12.5]
        center = float(np.median(members))
        if any(abs(center - previous) / previous <= .06 for previous in centers):
            continue
        centers.append(center)
        selected = [(time, rpm) for time, rpm in observed if abs(rpm / center - 1) <= .03]
        groups: list[list[tuple[int, float]]] = []
        for value in selected:
            if not groups or value[0] != groups[-1][-1][0] + 1:
                groups.append([])
            groups[-1].append(value)
        windows = []
        for group in groups:
            duration = len(group)
            turns = sum(rpm for _, rpm in group) / 60 / 10.88
            if duration >= 12 and turns >= 10:
                windows.append({
                    "start_receipt_seconds": group[0][0], "end_receipt_seconds": group[-1][0] + 1,
                    "duration_seconds": duration, "estimated_turns_from_second_medians": turns,
                })
        if windows:
            bands.append({"motor_rpm_center": center, "rotor_rpm_center": center / 10.88,
                          "relative_half_width": .03, "windows": windows})
    return bands


def associate_collective(measurements: list[dict], outputs: list[dict], bands: list[dict], offset: float,
                         sensitivity: dict[float, dict] | None = None) -> list[dict]:
    times = np.array([float(row["receipt_elapsed_s"]) for row in outputs])
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("Need strictly increasing servo-output observations")
    changes = []
    previous = None
    change_index = []
    for row in outputs:
        command = float(row["commanded_RAWES_THR"]) if row["commanded_RAWES_THR"] else None
        if command is not None and (previous is None or abs(command - previous) > 1e-5):
            changes.append(float(row["receipt_elapsed_s"]))
            previous = command
        change_index.append(len(changes) - 1)
    rows = []
    for measurement in measurements:
        row = dict(measurement)
        time = float(row["video_seconds"]) + offset
        row["experiment_receive_seconds"] = time
        index = min(int(np.searchsorted(times, time)), len(times) - 1)
        if index and abs(times[index - 1] - time) <= abs(times[index] - time):
            index -= 1
        output = outputs[index]
        distance = abs(times[index] - time)
        row["output_observation_distance_seconds"] = float(distance)
        row["collective_output_fraction"] = float(output["output_collective_reconstructed_fraction"])
        row["commanded_collective_fraction"] = float(output["commanded_RAWES_THR"]) if output["commanded_RAWES_THR"] else None
        row["active_passive_hold"] = output["active_passive_hold"] == "True"
        row["steady_motor_rpm_band"] = None
        reasons = []
        if row["used_in_plot"] != "True":
            reasons.append("unaccepted_position_or_untrustworthy_motor_phase")
        if distance > .15 or not times[0] <= time <= times[-1]:
            reasons.append("no_nearby_servo_output")
        if not row["active_passive_hold"]:
            reasons.append("inactive_or_unconfirmed_hold")
        command = row["commanded_collective_fraction"]
        if command is None:
            reasons.append("no_command_reference")
        elif abs(command - row["collective_output_fraction"]) > .01:
            reasons.append("output_command_disagreement")
        cindex = change_index[index]
        since = time - changes[cindex] if cindex >= 0 else None
        until = changes[cindex + 1] - time if 0 <= cindex < len(changes) - 1 else None
        row["seconds_since_command_change"] = since
        row["seconds_until_command_change"] = until
        if since is None or since < 2 or (until is not None and until < .5):
            reasons.append("collective_transition_not_settled")
        rpm = float(row["mean_motor_rpm"]) if row["mean_motor_rpm"] else None
        for band in bands:
            if (rpm is not None and abs(rpm / band["motor_rpm_center"] - 1) <= .03
                    and any(window["start_receipt_seconds"] <= time < window["end_receipt_seconds"]
                            for window in band["windows"])):
                row["steady_motor_rpm_band"] = band["motor_rpm_center"]
                break
        if row["steady_motor_rpm_band"] is None:
            reasons.append("outside_long_steady_rpm_window")
        row["settled_steady_eligible_before_threshold_validation"] = not reasons
        if sensitivity is not None:
            validation = sensitivity.get(float(row["video_seconds"]))
            row["segmentation_threshold_robust"] = validation is not None and validation["threshold_robust_within_two_pixels"] == "True"
            row["segmentation_threshold_range_pixels"] = float(validation["threshold_position_range_pixels"]) if validation else None
            if not row["segmentation_threshold_robust"]:
                reasons.append("segmentation_not_threshold_robust")
        row["collective_eligible"] = not reasons
        row["collective_exclusion_reasons"] = ";".join(reasons)
        for field in ("x_at_y260_pixels", "root_relative_offset_pixels", "rotor_rpm"):
            row[field] = float(row[field]) if row[field] else None
        rows.append(row)
    return rows


def response_levels(rows: list[dict], field: str) -> list[dict]:
    levels: dict[float, list[dict]] = {}
    for row in rows:
        if row[field] is not None:
            level = round(row["collective_output_fraction"] * 20) / 20
            levels.setdefault(level, []).append(row)
    result = []
    for level, group in sorted(levels.items()):
        if len(group) < 3:
            continue
        values = np.array([row[field] for row in group])
        result.append({
            "collective_fraction_bin_center": level, "samples": len(group),
            "median_pixels": float(np.median(values)),
            "p25_pixels": float(np.percentile(values, 25)), "p75_pixels": float(np.percentile(values, 75)),
        })
    return result


def draw_collective(rows: list[dict], band: dict, output: Path, label: str) -> None:
    selected = [row for row in rows if row["collective_eligible"] and row["steady_motor_rpm_band"] == band["motor_rpm_center"]]
    image = np.full((1450, 1800, 3), 250, np.uint8)

    def text(value: str, position: tuple[int, int], scale: float = .65, bold: bool = False) -> None:
        cv2.putText(image, value, position, cv2.FONT_HERSHEY_SIMPLEX, scale, (30, 30, 30), 2 if bold else 1)

    text(f"Collective response at steady rotor RPM: {label}", (90, 45), .95, True)
    text(f'Motor {band["motor_rpm_center"]:.0f} RPM +/-3% | Rotor approximately {band["rotor_rpm_center"]:.1f} RPM | {len(selected)} observations', (90, 88), .75)
    text("Collective = reconstructed electrical servo-output command; not independently measured blade pitch.", (90, 125))
    for panel, (field, title) in enumerate((
        ("x_at_y260_pixels", "Absolute blade position at image row y=260 (pixels; higher = right)"),
        ("root_relative_offset_pixels", "Blade x minus adjacent cyan-root x (pixels; translation-referenced, not full motion compensation)"),
    )):
        values = [row[field] for row in selected if row[field] is not None]
        left, top, width, height = 130, 230 + panel * 570, 1500, 360
        text(title, (left, top - 28), .7)
        if not values:
            text("No bracketed root reference available for this panel.", (left + 200, top + 150), .8)
            continue
        ymin, ymax = np.floor(min(values) / 5) * 5 - 5, np.ceil(max(values) / 5) * 5 + 5

        def point(collective: float, position: float) -> tuple[int, int]:
            return (round(left + collective * width), round(top + height - (position - ymin) / (ymax - ymin) * height))

        for collective in np.linspace(0, 1, 11):
            x, _ = point(float(collective), float(ymin))
            cv2.line(image, (x, top), (x, top + height), (225, 225, 225), 1)
            text(f"{collective * 100:.0f}", (x - 10, top + height + 27), .55)
        for value in np.linspace(ymin, ymax, 6):
            _, y = point(0, float(value))
            cv2.line(image, (left, y), (left + width, y), (225, 225, 225), 1)
            text(f"{value:.0f}", (left - 65, y + 5), .55)
        text("Collective output command (%)", (left + 530, top + height + 65), .7)
        for blade, (_, color) in BLADES.items():
            group = [row for row in selected if row["blade"] == blade and row[field] is not None]
            faint = tuple(round(.5 * channel + .5 * 250) for channel in color)
            for row in group:
                cv2.circle(image, point(row["collective_output_fraction"], row[field]), 4, faint, 1, cv2.LINE_AA)
            levels = response_levels(group, field)
            for previous, current in zip(levels, levels[1:]):
                cv2.line(image, point(previous["collective_fraction_bin_center"], previous["median_pixels"]),
                         point(current["collective_fraction_bin_center"], current["median_pixels"]), color, 2, cv2.LINE_AA)
            for level in levels:
                c = level["collective_fraction_bin_center"]
                cv2.line(image, point(c, level["p25_pixels"]), point(c, level["p75_pixels"]), color, 2, cv2.LINE_AA)
                cv2.circle(image, point(c, level["median_pixels"]), 5, color, -1, cv2.LINE_AA)
    for index, (_, (name, color)) in enumerate(BLADES.items()):
        x = 70 + index * 435
        cv2.line(image, (x, 165), (x + 25, 165), color, 3)
        text(name, (x + 33, 170), .6)
    text("Threshold-robust observations only. Lines: bin medians (>=3 samples); bars: interquartile spread, not confidence.", (90, 1310), .6)
    text("Settled: >=2 seconds after command and >=0.5 seconds before next command; active outputs agree within 1%.", (90, 1345))
    text("Observational association: RPM is restricted, but cyclic, rig orientation, yaw and camera perspective remain.", (90, 1380))
    text("No yaw-rate exclusion. Root-relative offsets remove translation only; neither panel is calibrated physical deflection.", (90, 1415), .6)
    write_image(output, image)


def draw_timeline(rows: list[dict], outputs: list[dict], bands: list[dict], output: Path, label: str) -> None:
    image = np.full((1300, 1800, 3), 250, np.uint8)
    tmin = min(row["experiment_receive_seconds"] for row in rows)
    tmax = max(row["experiment_receive_seconds"] for row in rows)
    positions = [row["x_at_y260_pixels"] for row in rows if row["x_at_y260_pixels"] is not None]
    limits = ((min(positions) - 5, max(positions) + 5), (0., 90.), (0., 1.05))
    labels = ("Blade image x at y=260 (pixels)", "Recorded motor RPM / 10.88", "Active reconstructed collective output command")
    for panel, (lo, hi) in enumerate(limits):
        left, top, width, height = 130, 160 + panel * 335, 1500, 230

        def point(time: float, value: float) -> tuple[int, int]:
            return (round(left + (time - tmin) / (tmax - tmin) * width),
                    round(top + height - (value - lo) / (hi - lo) * height))

        cv2.putText(image, labels[panel], (left, top - 18), cv2.FONT_HERSHEY_SIMPLEX, .7, (30, 30, 30), 1)
        for band in bands:
            for window in band["windows"]:
                start = max(tmin, window["start_receipt_seconds"])
                end = min(tmax, window["end_receipt_seconds"])
                if end > start:
                    cv2.rectangle(image, point(start, hi), point(end, lo), (235, 248, 235), -1)
        for value in np.linspace(lo, hi, 5):
            _, y = point(tmin, float(value))
            cv2.line(image, (left, y), (left + width, y), (220, 220, 220), 1)
            cv2.putText(image, f"{value:.2f}" if panel == 2 else f"{value:.0f}", (45, y + 5), cv2.FONT_HERSHEY_SIMPLEX, .55, (30, 30, 30), 1)
        for time in np.linspace(tmin, tmax, 9):
            x, _ = point(float(time), lo)
            cv2.putText(image, f"{time:.0f}", (x - 10, top + height + 25), cv2.FONT_HERSHEY_SIMPLEX, .5, (30, 30, 30), 1)
        if panel < 2:
            for row in rows:
                field = "x_at_y260_pixels" if panel == 0 else "rotor_rpm"
                if row[field] is None or row["blade"] not in BLADES:
                    continue
                cv2.circle(image, point(row["experiment_receive_seconds"], row[field]), 3, BLADES[row["blade"]][1], -1, cv2.LINE_AA)
        else:
            previous = None
            for row in outputs:
                time = float(row["receipt_elapsed_s"])
                if not tmin <= time <= tmax or row["active_passive_hold"] != "True":
                    previous = None
                    continue
                value = float(row["output_collective_reconstructed_fraction"])
                if previous is not None and time - previous[0] <= .35:
                    cv2.line(image, point(*previous), point(time, value), (40, 40, 40), 2, cv2.LINE_AA)
                previous = (time, value)
    for text, y, scale in (
        (f"Side-view blade/telemetry timeline: {label}", 45, 1),
        ("Receipt elapsed seconds; video fitted to the motor-RPM signal, not UTC camera timestamps.", 90, .7),
        ("Green regions: long steady-RPM windows. Colored points: observed blade passages, not continuous tracks.", 1190, .65),
        ("Electrical collective is shown only during confirmed active hold; observation gaps are not joined.", 1230, .65),
        ("Unpowered manual rotation can lack motor RPM. Yaw/rig motion is not removed from image positions.", 1270, .65),
    ):
        cv2.putText(image, text, (90, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (30, 30, 30), 2 if y == 45 else 1)
    write_image(output, image)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment_name")
    args = parser.parse_args()
    directory = Path(r"videoanalysis\results") / (args.experiment_name + "_sideview")
    inventory = Path(r"videoanalysis\inventory") / args.experiment_name
    alignment = json.loads((directory / "rpm_video_alignment.json").read_text(encoding="utf-8"))
    offset = alignment["fit"]["telemetry_seconds_equals_video_seconds_plus"]
    bands = steady_rpm_bands(read_csv(inventory / "seconds.csv"))
    outputs = read_csv(inventory / "collective_output.csv")
    sensitivity = {float(row["video_seconds"]): row for row in read_csv(directory / "threshold_sensitivity.csv")}
    rows = associate_collective(read_csv(directory / "phase_guided" / "blade_positions.csv"), outputs, bands, offset, sensitivity)
    report = {
        "experiment": args.experiment_name,
        "collective_basis": "Inverse captured H3 mixer from RX servo outputs; electrical command fraction, not mechanical blade pitch.",
        "settled_after_command_seconds": 2, "settled_before_next_command_seconds": .5,
        "maximum_output_sample_distance_seconds": .15, "maximum_output_command_disagreement_fraction": .01,
        "steady_rpm_relative_half_width": .03,
        "minimum_steady_window_seconds": 12, "minimum_estimated_revolutions": 10,
        "measurement_rows": len(rows), "eligible_collective_rows": sum(row["collective_eligible"] for row in rows),
        "eligible_before_threshold_validation": sum(row["settled_steady_eligible_before_threshold_validation"] for row in rows),
        "required_threshold_robustness": "All three prespecified variants survive, with maximum position range <=2 pixels.",
        "exclusion_reasons": dict(Counter(reason for row in rows for reason in row["collective_exclusion_reasons"].split(";") if reason)),
        "bands": [],
        "limitations": [
            "Same-RPM restriction reduces speed confounding; this is not a controlled causal experiment.",
            "Cyclic control, yaw, rig attitude, phase-selective visibility and camera perspective may change.",
            "Root-relative image offsets remove observed root translation, not full rigid-body or perspective motion.",
            "No physical pitch sensor; normalized electrical output fractions must not be presented as measured blade angle.",
            "Command transients are excluded from settled response plots, not deleted from raw mappings or timelines.",
            "Bin interquartile ranges show variability, not confidence intervals or independent-revolution uncertainty.",
            "Threshold robustness rejects many visible passages and can introduce selection bias; all rejected measurements remain exported.",
        ],
    }
    for band in bands:
        selected = [row for row in rows if row["collective_eligible"] and row["steady_motor_rpm_band"] == band["motor_rpm_center"]]
        details = {**band, "eligible_samples": len(selected), "blades": {}}
        varying = False
        for blade in BLADES:
            group = [row for row in selected if row["blade"] == blade]
            absolute = response_levels(group, "x_at_y260_pixels")
            relative = response_levels(group, "root_relative_offset_pixels")
            varying |= len(absolute) >= 2
            details["blades"][blade] = {
                "samples": len(group), "absolute_position_levels": absolute, "root_relative_levels": relative,
                "absolute_high_minus_low_pixels": absolute[-1]["median_pixels"] - absolute[0]["median_pixels"] if len(absolute) >= 2 else None,
                "root_relative_high_minus_low_pixels": relative[-1]["median_pixels"] - relative[0]["median_pixels"] if len(relative) >= 2 else None,
            }
        details["has_replicated_changing_collective"] = varying
        details["plot"] = None
        if varying:
            name = f'collective_response_motor_{band["motor_rpm_center"]:.0f}.png'
            draw_collective(rows, band, directory / name, args.experiment_name.split("_")[0])
            details["plot"] = name
        report["bands"].append(details)
    draw_timeline(rows, outputs, bands, directory / "blade_collective_timeline.png", args.experiment_name.split("_")[0])
    write_rows(directory / "collective_measurements.csv", rows)
    (directory / "collective_response.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "bands"}, indent=2))
    for band in report["bands"]:
        print(json.dumps({"motor_rpm": band["motor_rpm_center"], "rotor_rpm": band["rotor_rpm_center"],
                          "steady_windows": band["windows"], "samples": band["eligible_samples"],
                          "plot": band["plot"], "blade_sample_counts": {blade: detail["samples"] for blade, detail in band["blades"].items()}}, indent=2))


if __name__ == "__main__":
    main()
