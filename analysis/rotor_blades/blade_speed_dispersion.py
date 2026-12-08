"""Relate fixed-row blade measurements to video-derived rotor speed.

Run: uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.blade_speed_dispersion <path-to-events.json>

Consumes the phase-event export from the side-view OpenCV investigation.
Only complete, regularly spaced red/yellow/blue/yellow cycles are used.
The regression uses non-overlapping cycles, not every overlapping window.
Results are image-space associations, not calibrated deflection or motor RPM.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


HEIGHTS = (160, 260, 360)
PATTERNS = (
    ["red", "yellow", "blue", "yellow", "red"],
    ["blue", "yellow", "red", "yellow", "blue"],
)


def complete_cycles(events: list[dict]) -> list[dict]:
    cycles = []
    previous_time = -float("inf")
    segment = 1
    event_segments = []
    for event in events:
        time = event["time_seconds"]
        if not np.isfinite(time) or time <= previous_time:
            raise ValueError("Phase events must have finite, strictly increasing timestamps")
        if np.isfinite(previous_time) and time - previous_time > 10:
            segment += 1
        event_segments.append(segment)
        previous_time = time
    for i in range(len(events) - 4):
        window = events[i:i + 5]
        if [event["color"] for event in window] not in PATTERNS:
            continue
        times = np.array([event["time_seconds"] for event in window])
        gaps = np.diff(times)
        if max(gaps) / min(gaps) > 1.5:
            continue
        if any(event.get("x_at_y260") is None for event in window):
            continue
        cycle = {
            "start_seconds": float(times[0]),
            "end_seconds": float(times[-1]),
            "midpoint_seconds": float((times[0] + times[-1]) / 2),
            "rotor_rpm": float(60 / (times[-1] - times[0])),
            "anchor_color": window[0]["color"],
            "quarter_period_max_min_ratio": float(max(gaps) / min(gaps)),
            "segment": event_segments[i],
        }
        for height in HEIGHTS:
            key = f"x_at_y{height}"
            if any(event.get(key) is None for event in window):
                continue
            xs = np.array([(window[0][key] + window[-1][key]) / 2]
                          + [event[key] for event in window[1:4]])
            if not np.all(np.isfinite(xs)):
                raise ValueError("Accepted blade measurements must be finite")
            cycle[f"spread_y{height}_pixels"] = float(np.ptp(xs))
            cycle[f"std_y{height}_pixels"] = float(np.std(xs))
            blue = [event[key] for event in window if event["color"] == "blue"]
            red = [event[key] for event in window if event["color"] == "red"]
            cycle[f"blue_minus_red_y{height}_pixels"] = float(np.mean(blue) - np.mean(red))
        cycles.append(cycle)
    if not cycles:
        raise ValueError("No complete cycles with valid y=260 measurements")
    last_selected_end = -float("inf")
    for cycle in cycles:
        cycle["used_in_fit"] = cycle["start_seconds"] >= last_selected_end
        if cycle["used_in_fit"]:
            last_selected_end = cycle["end_seconds"]
    return cycles


def fit_relationship(cycles: list[dict], field: str, power: int) -> dict[str, float | int]:
    accepted = [cycle for cycle in cycles if cycle["used_in_fit"] and field in cycle]
    if len(accepted) < 3:
        raise ValueError(f"Need at least three non-overlapping cycles for {field}")
    rpm = np.array([cycle["rotor_rpm"] for cycle in accepted])
    values = np.array([cycle[field] for cycle in accepted])
    if np.ptp(rpm) <= 0 or np.ptp(values) <= 0:
        raise ValueError("Cannot estimate a speed relationship without variation")
    slope, intercept = np.polyfit(rpm ** power, values, 1)
    predicted = slope * rpm ** power + intercept
    return {
        "cycles": len(accepted), "rpm_power": power,
        "coefficient": float(slope), "intercept_pixels": float(intercept),
        "r_squared": float(1 - np.sum((values - predicted) ** 2) / np.sum((values - values.mean()) ** 2)),
        "residual_rmse_pixels": float(np.sqrt(np.mean((values - predicted) ** 2))),
        "rotor_rpm_min": float(rpm.min()), "rotor_rpm_max": float(rpm.max()),
    }


def draw_plot(cycles: list[dict], model: dict[str, float | int], output: Path) -> None:
    import cv2

    image = np.full((1050, 1700, 3), 250, np.uint8)
    left, top, width, height = 130, 180, 1430, 690

    def point(rpm: float, spread: float) -> tuple[int, int]:
        return round(left + (rpm - 25) / 30 * width), round(top + height - (spread - 10) / 60 * height)

    for rpm in range(25, 56, 5):
        x, _ = point(rpm, 10)
        cv2.line(image, (x, top), (x, top + height), (220, 220, 220))
        cv2.putText(image, str(rpm), (x - 15, top + height + 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 1)
    for spread in range(10, 71, 10):
        _, y = point(25, spread)
        cv2.line(image, (left, y), (left + width, y), (220, 220, 220))
        cv2.putText(image, str(spread), (75, y + 6), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 1)
    for cycle in cycles:
        if not cycle["used_in_fit"]:
            cv2.circle(image, point(cycle["rotor_rpm"], cycle["spread_y260_pixels"]), 5, (190, 190, 190), 1)
    curve = np.array([point(rpm, model["intercept_pixels"] + model["coefficient"] * rpm ** 2)
                      for rpm in np.linspace(model["rotor_rpm_min"], model["rotor_rpm_max"], 150)], np.int32)
    cv2.polylines(image, [curve], False, (40, 40, 40), 2)
    colors = ((210, 95, 20), (20, 130, 220))
    for cycle in cycles:
        if cycle["used_in_fit"]:
            color = colors[(cycle["segment"] - 1) % len(colors)]
            cv2.circle(image, point(cycle["rotor_rpm"], cycle["spread_y260_pixels"]), 7, color, -1)
    texts = [
        ("Apparent blade spread increases with rotor speed", 40, .95),
        ("Spread = max(x) - min(x) across four blades; fixed image row y=260", 80, .7),
        (f'Spread ~= {model["intercept_pixels"]:.2f} + {model["coefficient"]:.5f} * RPM^2 pixels', 120, .75),
        (f'{model["cycles"]} non-overlapping cycles; R^2={model["r_squared"]:.3f}; residual RMS={model["residual_rmse_pixels"]:.2f} pixels', 155, .65),
        ("Rotor RPM from same-blade video phase timing (not motor/ESC RPM)", 940, .75),
        ("Blue/orange: first/second video segment. Gray: overlapping windows excluded from fit.", 985, .6),
        ("Image-space association only; not calibrated tip deflection or evidence of causality.", 1020, .6),
    ]
    for text, y, scale in texts:
        cv2.putText(image, text, (100, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 2 if y == 40 else 1)
    cv2.putText(image, "Pixels", (25, 165), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 1)
    if not cv2.imwrite(str(output), image):
        raise RuntimeError(f"Cannot write {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("events", type=Path)
    args = parser.parse_args()
    events = json.loads(args.events.read_text(encoding="utf-8"))
    cycles = complete_cycles(events)
    selected = [cycle for cycle in cycles if cycle["used_in_fit"]]
    report = {
        "source": str(args.events.resolve()),
        "complete_cycle_windows": len(cycles),
        "non_overlapping_cycles": len(selected),
        "method": "60 / same-blade full-cycle duration; four-blade max-min x spread; average repeated anchor x at cycle endpoints",
        "spacing_gate": "Maximum/minimum consecutive quarter-period <= 1.5; reject incomplete color sequences",
        "fits": {},
        "rpm_bins": [],
        "limitations": [
            "RPM is an average over one rotor revolution, not instantaneous motor or ESC RPM.",
            "Measurements are apparent image-x separation at a fixed image row and upper-marker phase, not nearest-pass tip positions.",
            "Only accepted detector events and complete cycles are represented; coverage is selective.",
            "Non-overlapping cycles still share operating conditions; no independence-based confidence interval is claimed.",
            "Speed-squared dependence is an empirical fit, not proof of centrifugal or aerodynamic causality.",
            "Do not extrapolate beyond the measured RPM range or convert to physical distance without calibration.",
        ],
    }
    for height in HEIGHTS:
        field = f"spread_y{height}_pixels"
        report["fits"][str(height)] = {
            "linear_rpm": fit_relationship(cycles, field, 1),
            "squared_rpm": fit_relationship(cycles, field, 2),
        }
    for low, high in ((27, 35), (35, 40), (40, 45), (45, 51)):
        group = [cycle for cycle in selected if low <= cycle["rotor_rpm"] < high]
        if not group:
            continue
        report["rpm_bins"].append({
            "lower_rpm_inclusive": low, "upper_rpm_exclusive": high, "cycles": len(group),
            "mean_rpm": float(np.mean([cycle["rotor_rpm"] for cycle in group])),
            "median_spread_pixels": float(np.median([cycle["spread_y260_pixels"] for cycle in group])),
        })
    for segment in sorted({cycle["segment"] for cycle in selected}):
        group = [cycle for cycle in selected if cycle["segment"] == segment]
        report.setdefault("segment_fits", {})[str(segment)] = fit_relationship(group, "spread_y260_pixels", 2)
    report["alternative_std_metric_fit"] = fit_relationship(cycles, "std_y260_pixels", 2)
    directory = args.events.parent
    with (directory / "speed_dispersion_cycles.csv").open("w", newline="", encoding="utf-8") as f:
        fields = list(dict.fromkeys(key for cycle in cycles for key in cycle))
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(cycles)
    (directory / "speed_dispersion.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    draw_plot(cycles, report["fits"]["260"]["squared_rpm"], directory / "speed_dispersion.jpg")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
