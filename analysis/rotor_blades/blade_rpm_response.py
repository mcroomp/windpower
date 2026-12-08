"""Plot identified blades' absolute image-x positions against recorded rotor RPM.

Run with uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.blade_rpm_response <video-analysis-directory>.

Consumes events.json and the saved RPM-alignment exports. RPM is time-averaged
over 0.30 seconds centered on each blade observation, without extrapolation.
Unresolved yellow identities remain in the CSV but not the four-blade graph.
No yaw-rate or low-speed filter is applied. These are fixed-row image positions,
not calibrated blade-tip deflections; both acceleration and deceleration remain.
Also exports an overlapping graph of least-squares quadratic fits to all plotted
observations, fit coefficients and residual statistics. Curves are drawn only
over each blade's observed RPM range; the fits are descriptive, not physical laws.
"""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from analysis.rotor_blades.video_rpm_alignment import RpmIntegral, write_rows


BLADES = {
    "red": ("Red", (45, 50, 205)),
    "yellow_after_red": ("Yellow following red", (20, 155, 205)),
    "blue": ("Blue", (200, 100, 25)),
    "yellow_after_blue": ("Yellow following blue", (20, 110, 225)),
}
HALF_WINDOW_SECONDS = .15


def correlate_events(events: list[dict], trace: RpmIntegral, ratio: float, restart: float) -> list[dict]:
    if not np.isfinite(ratio) or ratio <= 0 or not np.isfinite(restart):
        raise ValueError("Need a positive motor/rotor conversion and finite restart time")
    rows = []
    for event in events:
        time = float(event["time_seconds"])
        x = event.get("x_at_y260")
        if not np.isfinite(time) or (x is not None and not np.isfinite(x)):
            raise ValueError("Blade times and available positions must be finite")
        left, right = time - HALF_WINDOW_SECONDS, time + HALF_WINDOW_SECONDS
        covered = left >= trace.time[0] and right <= trace.time[-1]
        rpm = (float(trace.between(np.array([left]), np.array([right]), 0)[0])
               * 60 / (right - left)) if covered else None
        reasons = []
        if event["blade"] not in BLADES:
            reasons.append("unresolved_blade_identity")
        if x is None:
            reasons.append("missing_y260_position")
        if not covered:
            reasons.append("incomplete_rpm_window")
        if "rpm_phase_eligible" in event and not event["rpm_phase_eligible"]:
            reasons.append("inconsistent_motor_turns")
        root_x = event.get("root_reference_x_pixels")
        rows.append({
            "blade": event["blade"], "video_seconds": time, "run": 1 if time < restart else 2,
            "x_at_y260_pixels": x, "mean_motor_rpm": rpm,
            "rotor_rpm": rpm / ratio if rpm is not None else None,
            "root_reference_x_pixels": root_x,
            "root_relative_offset_pixels": x - root_x if x is not None and root_x is not None else None,
            "used_in_plot": not reasons, "exclusion_reasons": ";".join(reasons),
        })
    return rows


def bin_medians(rows: list[dict]) -> list[dict]:
    bins: dict[int, list[dict]] = {}
    for row in rows:
        if row["used_in_plot"]:
            bins.setdefault(int(np.floor(row["rotor_rpm"] / 5)) * 5, []).append(row)
    return [
        {"lower_rotor_rpm_inclusive": low, "upper_rotor_rpm_exclusive": low + 5,
         "samples": len(group), "median_rotor_rpm": float(np.median([r["rotor_rpm"] for r in group])),
         "median_x_pixels": float(np.median([r["x_at_y260_pixels"] for r in group]))}
        for low, group in sorted(bins.items()) if len(group) >= 2
    ]


def fit_blade_curve(rows: list[dict]) -> dict[str, float | int]:
    accepted = [row for row in rows if row["used_in_plot"]]
    if len(accepted) < 4:
        raise ValueError("Need at least four accepted positions for a quadratic blade fit")
    rpm = np.array([row["rotor_rpm"] for row in accepted], dtype=float)
    position = np.array([row["x_at_y260_pixels"] for row in accepted], dtype=float)
    if not np.all(np.isfinite(rpm)) or not np.all(np.isfinite(position)):
        raise ValueError("Quadratic blade fit requires finite RPM and positions")
    if len(np.unique(rpm)) < 3 or np.ptp(position) <= 0:
        raise ValueError("Quadratic blade fit requires three distinct speeds and position variation")
    a, b, c = np.polyfit(rpm, position, 2)
    residual = position - np.polyval([a, b, c], rpm)
    return {
        "samples": len(accepted),
        "quadratic_pixels_per_rpm_squared": float(a),
        "linear_pixels_per_rpm": float(b),
        "intercept_pixels": float(c),
        "r_squared": float(1 - np.sum(residual ** 2) / np.sum((position - position.mean()) ** 2)),
        "residual_rmse_pixels": float(np.sqrt(np.mean(residual ** 2))),
        "rotor_rpm_min": float(rpm.min()), "rotor_rpm_max": float(rpm.max()),
    }


def draw_curves(rows: list[dict], models: dict[str, dict], ratio: float, output: Path) -> None:
    import cv2

    accepted = [row for row in rows if row["used_in_plot"]]
    curves = {}
    for blade, model in models.items():
        rpm = np.linspace(model["rotor_rpm_min"], model["rotor_rpm_max"], 250)
        position = np.polyval([model["quadratic_pixels_per_rpm_squared"],
                               model["linear_pixels_per_rpm"], model["intercept_pixels"]], rpm)
        curves[blade] = (rpm, position)
    positions = [row["x_at_y260_pixels"] for row in accepted]
    for _, values in curves.values():
        positions.extend(values.tolist())
    xmin = np.floor(min(row["rotor_rpm"] for row in accepted) / 10) * 10
    xmax = np.ceil(max(row["rotor_rpm"] for row in accepted) / 10) * 10
    ymin, ymax = np.floor(min(positions) / 10) * 10 - 10, np.ceil(max(positions) / 10) * 10 + 10
    image = np.full((1300, 1800, 3), 250, np.uint8)
    left, top, width, height = 140, 230, 1500, 630

    def text(value: str, position: tuple[int, int], scale: float = .65, bold: bool = False) -> None:
        cv2.putText(image, value, position, cv2.FONT_HERSHEY_SIMPLEX, scale, (35, 35, 35), 2 if bold else 1)

    def point(rpm: float, position: float) -> tuple[int, int]:
        return (round(left + (rpm - xmin) / (xmax - xmin) * width),
                round(top + height - (position - ymin) / (ymax - ymin) * height))

    text("Per-blade response to rotor RPM: overlapping fitted curves", (90, 45), 1.05, True)
    text("Least-squares quadratics fitted to individual observations, not the binned medians.", (90, 90), .75)
    text(f"Fixed image row y=260 | Rotor RPM = recorded motor RPM / {ratio:.2f} | 0.30-second RPM average", (90, 128))
    text("Faint circles: first run. Faint triangles: second run. Solid curves: x = a * RPM^2 + b * RPM + c.", (90, 165))
    text("Absolute image x (pixels; higher = farther right in the video)", (left, top - 25))
    for rpm in np.arange(xmin, xmax + 1, 5):
        x, _ = point(float(rpm), float(ymin))
        cv2.line(image, (x, top), (x, top + height), (222, 222, 222))
        text(f"{rpm:.0f}", (x - 12, top + height + 30), .6)
    for value in np.arange(ymin, ymax + 1, 10):
        _, y = point(float(xmin), float(value))
        cv2.line(image, (left, y), (left + width, y), (222, 222, 222))
        text(f"{value:.0f}", (left - 55, y + 5), .6)
    text("Rotor RPM", (left + width // 2 - 55, top + height + 68), .75)
    for blade, (_, color) in BLADES.items():
        faint = tuple(round(.5 * channel + .5 * 250) for channel in color)
        for row in accepted:
            if row["blade"] != blade:
                continue
            x, y = point(row["rotor_rpm"], row["x_at_y260_pixels"])
            if row["run"] == 1:
                cv2.circle(image, (x, y), 5, faint, 2, cv2.LINE_AA)
            else:
                triangle = np.array([(x, y - 5), (x - 5, y + 4), (x + 5, y + 4)], np.int32)
                cv2.fillConvexPoly(image, triangle, faint, cv2.LINE_AA)
    for index, (blade, (label, color)) in enumerate(BLADES.items()):
        rpm, positions = curves[blade]
        curve = np.array([point(float(r), float(x)) for r, x in zip(rpm, positions)], np.int32)
        cv2.polylines(image, [curve], False, color, 3, cv2.LINE_AA)
        model = models[blade]
        y = 975 + 46 * index
        cv2.line(image, (100, y - 7), (150, y - 7), color, 4, cv2.LINE_AA)
        text(f'{label} (n={model["samples"]}, R^2={model["r_squared"]:.3f}, '
             f'RMS={model["residual_rmse_pixels"]:.2f} pixels): '
             f'x = {model["quadratic_pixels_per_rpm_squared"]:+.4f} RPM^2 '
             f'{model["linear_pixels_per_rpm"]:+.3f} RPM {model["intercept_pixels"]:+.2f}', (170, y), .64)
    text("Each curve stops at that blade's measured RPM limits. Both speed-up and slow-down are included.", (90, 1190))
    text(f"All {len(accepted)} accepted identified observations retained; no yaw-rate, low-speed or outlier rejection.", (90, 1225))
    text("Descriptive image-space fits, not physical deflection laws. Camera/rig/yaw motion is not removed.", (90, 1260))
    if not cv2.imwrite(str(output), image):
        raise RuntimeError(f"Cannot write {output}")


def draw_response(rows: list[dict], ratio: float, output: Path) -> None:
    import cv2

    accepted = [row for row in rows if row["used_in_plot"]]
    if not accepted:
        raise ValueError("No identified blade positions with full RPM coverage")
    xmin = np.floor(min(row["rotor_rpm"] for row in accepted) / 10) * 10
    xmax = np.ceil(max(row["rotor_rpm"] for row in accepted) / 10) * 10 + 10
    ymin = np.floor(min(row["x_at_y260_pixels"] for row in accepted) / 10) * 10 - 10
    ymax = np.ceil(max(row["x_at_y260_pixels"] for row in accepted) / 10) * 10 + 10
    image = np.full((1300, 1800, 3), 250, np.uint8)

    def text(value: str, position: tuple[int, int], scale: float = .65, bold: bool = False) -> None:
        cv2.putText(image, value, position, cv2.FONT_HERSHEY_SIMPLEX, scale, (35, 35, 35), 2 if bold else 1)

    text("How each blade's apparent position changes with rotor RPM", (90, 45), 1.05, True)
    text(f"Fixed image row y=260 | Rotor RPM = recorded motor RPM / {ratio:.2f}", (90, 85), .75)
    text("RPM: 0.30-second local average. Blade positions: individual accepted observations, not smoothed.", (90, 120))
    text("Circles: first run. Triangles: second run. Lines: 5-RPM bin medians with at least two observations.", (90, 150))
    for index, (blade, (label, color)) in enumerate(BLADES.items()):
        left, top = 120 + index % 2 * 870, 240 + index // 2 * 490
        width, height = 690, 340
        selected = [row for row in accepted if row["blade"] == blade]

        def point(rpm: float, x: float) -> tuple[int, int]:
            return (round(left + (rpm - xmin) / (xmax - xmin) * width),
                    round(top + height - (x - ymin) / (ymax - ymin) * height))

        for rpm in np.arange(xmin, xmax + 1, 10):
            x, _ = point(float(rpm), float(ymin))
            cv2.line(image, (x, top), (x, top + height), (222, 222, 222))
            text(f"{rpm:.0f}", (x - 12, top + height + 27), .55)
        for value in np.arange(ymin, ymax + 1, 10):
            _, y = point(float(xmin), float(value))
            cv2.line(image, (left, y), (left + width, y), (222, 222, 222))
            text(f"{value:.0f}", (left - 48, y + 5), .55)
        text(f"{label}  (n={len(selected)})", (left, top - 28), .8, True)
        text("Absolute image x (pixels)", (left, top - 60), .55)
        text("Rotor RPM", (left + 280, top + height + 60), .65)
        for row in selected:
            x, y = point(row["rotor_rpm"], row["x_at_y260_pixels"])
            if row["run"] == 1:
                cv2.circle(image, (x, y), 5, color, 2, cv2.LINE_AA)
            else:
                triangle = np.array([(x, y - 6), (x - 6, y + 5), (x + 6, y + 5)], np.int32)
                cv2.fillConvexPoly(image, triangle, color, cv2.LINE_AA)
        medians = bin_medians(selected)
        for previous, current in zip(medians, medians[1:]):
            if current["lower_rotor_rpm_inclusive"] - previous["lower_rotor_rpm_inclusive"] == 5:
                cv2.line(image, point(previous["median_rotor_rpm"], previous["median_x_pixels"]),
                         point(current["median_rotor_rpm"], current["median_x_pixels"]), color, 2, cv2.LINE_AA)
        for median in medians:
            cv2.drawMarker(image, point(median["median_rotor_rpm"], median["median_x_pixels"]),
                           color, cv2.MARKER_CROSS, 14, 2, cv2.LINE_AA)
    unresolved = sum("unresolved_blade_identity" in row["exclusion_reasons"] for row in rows)
    text("Same axes in every panel. Higher x = farther right in the video. Both speed-up and slow-down are included.", (90, 1190))
    text(f"{unresolved} unresolved yellow identities omitted. Invalid RPM windows omitted. Yellow labels describe passage order.", (90, 1225))
    text("Image-space response only: camera/rig/yaw motion is not removed. No yaw-rate or low-RPM exclusions.", (90, 1260))
    if not cv2.imwrite(str(output), image):
        raise RuntimeError(f"Cannot write {output}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("analysis_directory", type=Path)
    args = parser.parse_args()
    directory = args.analysis_directory
    alignment = json.loads((directory / "rpm_video_alignment.json").read_text(encoding="utf-8"))
    ratio = float(alignment["fit"]["effective_motor_turns_per_visible_turn"])
    with (directory / "video_aligned_rpm.csv").open(newline="", encoding="utf-8") as stream:
        samples = list(csv.DictReader(stream))
    trace = RpmIntegral.from_samples(np.array([float(row["video_seconds"]) for row in samples]),
                                     np.array([float(row["motor_rpm"]) for row in samples]))
    visits = json.loads((directory / "revolution_count_visits.json").read_text(encoding="utf-8"))["blue"]
    times = np.array([visit["time_seconds"] for visit in visits])
    gap = int(np.argmax(np.diff(times)))
    restart = float((times[gap] + times[gap + 1]) / 2)
    events = json.loads((directory / "events.json").read_text(encoding="utf-8"))
    rows = correlate_events(events, trace, ratio, restart)
    summary = {}
    for blade in BLADES:
        accepted = [row for row in rows if row["blade"] == blade and row["used_in_plot"]]
        summary[blade] = {
            "samples": len(accepted),
            "samples_by_run": dict(Counter(row["run"] for row in accepted)),
            "bin_medians": bin_medians(accepted),
            "quadratic_fit": fit_blade_curve(accepted),
        }
    report = {
        "source_events": str((directory / "events.json").resolve()),
        "rpm_average_window_seconds": HALF_WINDOW_SECONDS * 2,
        "motor_to_rotor_ratio": ratio, "run_split_video_seconds": restart,
        "run_split_method": "Midpoint of largest independently counted blue-passage gap",
        "input_events": len(rows), "plotted_events": sum(row["used_in_plot"] for row in rows),
        "exclusion_reasons": dict(Counter(reason for row in rows for reason in row["exclusion_reasons"].split(";") if reason)),
        "blades": summary,
        "limitations": [
            "Absolute image-x positions at y=260, not nearest-camera blade-tip positions.",
            "Yellow identities are inferred from neighboring red/blue passages, not verified black-tip identity.",
            "Bin medians describe sampled positions, not causal models or confidence bounds.",
            "Quadratic curves are ordinary least-squares fits to all accepted identified observations.",
            "Curve domains stop at observed RPM limits; coefficients are not physical deflection laws.",
            "No yaw or low-speed exclusions; both acceleration and deceleration included.",
            "Camera, rig and yaw movement can contribute to the apparent position changes.",
            "No RPM extrapolation beyond the recorded interval.",
        ],
    }
    draw_response(rows, ratio, directory / "blade_rpm_response.png")
    models = {blade: details["quadratic_fit"] for blade, details in summary.items()}
    draw_curves(rows, models, ratio, directory / "blade_rpm_curves.png")
    write_rows(directory / "blade_rpm_curve_fits.csv", [
        {"blade": blade, **model} for blade, model in models.items()
    ])
    write_rows(directory / "blade_rpm_response.csv", rows)
    (directory / "blade_rpm_response.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
