"""Count rotor revolutions independently of precision position-fit acceptance.

Run with uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.analyze_rotor_coverage <video> <events.json>.
The counting signal is a full colored-connector excursion through the upper
sector, not acceptance of its sub-frame quadratic phase or blade position fit.
"""

import argparse
import bisect
import csv
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from analysis.rotor_blades.rotor_video import connector_visits, root_candidates, write_image


def capture_coverage(visits: dict, events: list[dict]) -> list[dict]:
    blue = visits["blue"]
    times = [visit["time_seconds"] for visit in blue]
    if len(times) < 2:
        raise ValueError("Need at least two independently counted blue passages")
    revolutions = []
    for i, (start, end) in enumerate(zip(times, times[1:])):
        revolutions.append({
            "revolution": i + 1, "start_seconds": start, "end_seconds": end,
            "rotor_rpm": 60 / (end - start),
            "red_full_visit_witness": any(start <= red["time_seconds"] < end for red in visits["red"]),
            "passes": {},
        })
    for event in events:
        time = event["time_seconds"]
        if event["color"] == "blue":
            i = min(range(len(times)), key=lambda j: abs(times[j] - time))
            if abs(times[i] - time) > .15:
                raise ValueError("Accepted blue phase is not matched by the independent passage counter")
            slot = "blue"
        else:
            i = bisect.bisect_right(times, time) - 1
            if not 0 <= i < len(revolutions):
                continue
            if event["color"] == "red":
                slot = "red"
            else:
                phase = (time - times[i]) / (times[i + 1] - times[i])
                slot = "yellow_after_blue" if phase < .5 else "yellow_after_red"
        if i >= len(revolutions):
            continue
        if slot in revolutions[i]["passes"]:
            raise ValueError(f"Multiple accepted detections in revolution {i + 1}, slot {slot}")
        revolutions[i]["passes"][slot] = event
    for revolution in revolutions:
        events_here = list(revolution.pop("passes").values())
        revolution["accepted_phase_events"] = len(events_here)
        revolution["usable_blade_positions_any_row"] = sum(
            any(event.get(f"x_at_y{height}") is not None for height in (160, 260, 360))
            for event in events_here
        )
        revolution["usable_blade_positions_y260"] = sum(
            event.get("x_at_y260") is not None for event in events_here
        )
        revolution["identified_positions_y260"] = sum(
            event.get("x_at_y260") is not None and event["blade"] != "yellow_unresolved"
            for event in events_here
        )
        revolution["measured_colors"] = ",".join(event["color"] for event in events_here)
    return revolutions


def coverage_summary(revolutions: list[dict], field: str) -> dict:
    histogram = Counter(revolution[field] for revolution in revolutions)
    count = len(revolutions)
    passes = sum(revolution[field] for revolution in revolutions)
    return {
        "revolutions": count, "histogram_blades_captured": dict(sorted(histogram.items())),
        "at_least_one_revolutions": count - histogram[0],
        "at_least_one_percent": (count - histogram[0]) / count * 100,
        "all_four_revolutions": histogram[4], "all_four_percent": histogram[4] / count * 100,
        "usable_blade_passes": passes, "expected_blade_passes": count * 4,
        "blade_pass_capture_percent": passes / (count * 4) * 100,
    }


def evidence_plot(revolutions: list[dict], output: Path) -> None:
    image = np.full((1000, 1740, 3), 250, np.uint8)
    left, top, width, height = 100, 160, 1560, 360
    step = width / len(revolutions)
    palette = ((30, 30, 210), (20, 130, 230), (30, 190, 210), (170, 170, 20), (40, 160, 30))
    for n in range(5):
        y = top + height - n * 85
        cv2.line(image, (left, y), (left + width, y), (220, 220, 220))
        cv2.putText(image, str(n), (55, y + 6), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 1)
    speed_points = []
    for i, revolution in enumerate(revolutions):
        n = revolution["usable_blade_positions_any_row"]
        x = round(left + i * step)
        y = top + height - n * 85
        cv2.rectangle(image, (x + 2, y - (5 if n == 0 else 0)),
                      (round(x + step) - 2, top + height), palette[n], -1)
        speed_y = round(880 - revolution["rotor_rpm"] / 65 * 250)
        speed_points.append((round(x + step / 2), speed_y))
        if (i + 1) % 5 == 0 or i == 0:
            cv2.putText(image, str(i + 1), (x, 555), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 0), 1)
    for speed in (0, 20, 40, 60):
        y = round(880 - speed / 65 * 250)
        cv2.line(image, (left, y), (left + width, y), (220, 220, 220))
        cv2.putText(image, str(speed), (50, y + 5), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 0), 1)
    cv2.polylines(image, [np.array(speed_points, np.int32)], False, (170, 70, 20), 2)
    for text, y, scale in (
        ("Position capture per independently counted revolution", 45, 1),
        ("Top: blades with accepted position at any measured image row (0 to 4)", 95, .75),
        ("Revolution number: successive blue-connector upper-sector passages", 600, .7),
        ("Video-derived mean rotor RPM", 635, .7),
        ("Only fully bracketed revolutions; initial/final partial turns excluded.", 935, .7),
        ("This is the current precision detector's yield, not the information limit of the video.", 975, .65),
    ):
        cv2.putText(image, text, (90, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 2 if y == 45 else 1)
    write_image(output, image)


def counter_validation(video: Path, rows: list[dict], visits: dict, output: Path) -> None:
    targets = (55.978, 83.306, 87.296, 99.925, 140.736, 146.069)
    selected = [min(visits["blue"], key=lambda visit: abs(visit["time_seconds"] - time)) for time in targets]
    frames = []
    labels = []
    for visit in selected:
        for label, time in (("enter", visit["start_seconds"]), ("peak", visit["time_seconds"]), ("exit", visit["end_seconds"])):
            row = min(rows, key=lambda row: abs(row["time_seconds"] - time))
            frames.append(row["frame"])
            labels.append(f'{label}: {row["time_seconds"]:.3f} seconds')
    wanted = set(frames)
    panels = {}
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot reopen {video}")
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index in wanted:
            crop = frame[350:630, 730:1050].copy()
            roots = [r for r in rows[index]["roots"] if r["color"] == "blue" and r["area"] >= 65]
            if roots:
                root = max(roots, key=lambda r: r["area"])
                cv2.circle(crop, (round(root["x"] - 730), round(root["y"] - 350)), 16, (0, 255, 0), 2)
            panels[index] = cv2.resize(crop, (480, 420))
        index += 1
    cap.release()
    if index != len(rows) or wanted != set(panels):
        raise RuntimeError("Counter validation frames do not match the initial decode")
    tiles = []
    for index, label in zip(frames, labels):
        tile = panels[index].copy()
        cv2.rectangle(tile, (0, 0), (479, 38), (20, 20, 20), -1)
        cv2.putText(tile, label, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 1)
        tiles.append(tile)
    write_image(output, np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("events", type=Path)
    args = parser.parse_args()
    events = json.loads(args.events.read_text(encoding="utf-8"))
    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {args.video}")
    rows = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        rows.append({"frame": len(rows), "time_seconds": cap.get(cv2.CAP_PROP_POS_MSEC) / 1000,
                     "roots": root_candidates(frame)})
    cap.release()
    visits = {color: connector_visits(rows, color) for color in ("blue", "red")}
    revolutions = capture_coverage(visits, events)
    report = {
        "source_video": str(args.video.resolve()),
        "decoded_frames": len(rows),
        "independent_connector_visits": {color: len(values) for color, values in visits.items()},
        "counted_interval_start_seconds": visits["blue"][0]["time_seconds"],
        "counted_interval_end_seconds": visits["blue"][-1]["time_seconds"],
        "any_measured_row": coverage_summary(revolutions, "usable_blade_positions_any_row"),
        "primary_row_y260": coverage_summary(revolutions, "usable_blade_positions_y260"),
        "identified_primary_row_y260": coverage_summary(revolutions, "identified_positions_y260"),
        "rpm_groups": [],
        "limitations": [
            "Denominator is an independent video-based blue-passage count, not a manually certified ground-truth revolution count.",
            "Only complete blue-to-blue revolutions are counted; leading/trailing partial turns are excluded.",
            "One cycle spans the near-stop and restart; its RPM is a cycle average, not instantaneous speed.",
            "Information means an accepted blade-position measurement, not merely seeing the connector used to count turns.",
            "Precision-fit gates are unchanged. Low yield describes this detector, not an absence of recoverable video information.",
            "Multiple image rows from one blade pass count once; unresolved yellow identities still count as positional information.",
        ],
    }
    for low, high in ((0, 25), (25, 45), (45, 52), (52, 65)):
        group = [r for r in revolutions if low <= r["rotor_rpm"] < high]
        if group:
            report["rpm_groups"].append({
                "rpm_min_inclusive": low, "rpm_max_exclusive": high,
                **coverage_summary(group, "usable_blade_positions_any_row"),
            })
    output = args.events.parent
    (output / "revolution_count_visits.json").write_text(json.dumps(visits, indent=2, allow_nan=False), encoding="utf-8")
    with (output / "revolution_coverage.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(revolutions[0]))
        writer.writeheader()
        writer.writerows(revolutions)
    (output / "revolution_coverage.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    evidence_plot(revolutions, output / "revolution_coverage.jpg")
    counter_validation(args.video, rows, visits, output / "revolution_counter_validation.jpg")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
