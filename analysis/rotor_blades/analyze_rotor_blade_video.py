"""Clip-specific OpenCV feasibility analysis, not a calibrated blade-tip tracker.

Run with ``uv run --no-sync --with opencv-python-headless python`` followed by
``-m analysis.rotor_blades.analyze_rotor_blade_video``, the original side-view
video path and an output directory.
Measures raw image x at fixed image rows, at the uppermost cyan root marker
phase. This is neither a fixed physical blade radius nor the nearest-camera
phase. Colored connectors identify red/blue; yellow identity needs both
neighboring unique-color phases. Missing/ambiguous observations stay unresolved.
"""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from analysis.rotor_blades.rotor_video import blade_sections, fixed_phase_events, root_candidates, write_image


def write_evidence(video: Path, output: Path, rows: list[dict], events: list[dict]) -> list[dict]:
    target_times = (37.186, 37.549, 37.894, 38.250, 49.547, 49.859, 50.150, 50.450,
                    64.345, 64.644, 64.949, 65.257)
    selected = [min(events, key=lambda e: abs(e["time_seconds"] - t)) for t in target_times]
    if any(abs(event["time_seconds"] - target) > .1 for event, target in zip(selected, target_times)):
        raise RuntimeError("Missing validation phases: this evidence layout is specific to the selected experiment video")
    wanted = {e["frame"]: e for e in selected}
    near_times = (65.450, 65.493, 65.536, 65.600)
    near_frames = {min(rows, key=lambda row: abs(row["time_seconds"] - t))["frame"] for t in near_times}
    panels = {}
    near_panels = {}
    sensitivity = []
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot reopen {video}")
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index in wanted:
            event = wanted[index]
            variants = [blade_sections(frame, value, saturation) for value, saturation in ((200, 25), (215, 35), (230, 45))]
            for height in (160, 260, 360):
                base = rows[index]["sections"][str(height)]
                candidates = [s for s in base if 780 < s["x"] < 1020 and s["width"] <= 65]
                if len(candidates) != 1:
                    continue
                span = candidates[0]
                xs = []
                for variant in variants:
                    matches = [s for s in variant[str(height)] if abs(s["x"] - span["x"]) < 40 and s["width"] <= 65]
                    if len(matches) == 1:
                        xs.append(matches[0]["x"])
                sensitivity.append({"frame": index, "height": height,
                                    "valid_threshold_variants": len(xs),
                                    "x_spread_pixels": max(xs) - min(xs) if len(xs) == 3 else None})
                cv2.line(frame, (650, height), (1100, height), (0, 200, 0), 1)
                cv2.circle(frame, (round(span["x"]), height), 6, (0, 0, 255), 2)
                cv2.line(frame, (span["left"], height - 12), (span["left"], height + 12), (255, 0, 255), 2)
                cv2.line(frame, (span["right"], height - 12), (span["right"], height + 12), (255, 0, 255), 2)
            for root in rows[index]["roots"]:
                if root["color"] == event["color"] and root["cyan_supported"]:
                    cv2.circle(frame, (round(root["x"]), round(root["y"])), 12, (0, 255, 0), 2)
            crop = frame[:750, 650:1100].copy()
            cv2.rectangle(crop, (0, 0), (449, 90), (25, 25, 25), -1)
            cv2.putText(crop, event["blade"], (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
            cv2.putText(crop, f'frame {index}: {rows[index]["time_seconds"]:.3f} seconds', (8, 50), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
            x = event.get("x_at_y260")
            text = f"phase-fit x(y=260): {x:.1f} pixels" if x is not None else "x(y=260): rejected"
            cv2.putText(crop, text, (8, 76), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1)
            panels[index] = crop
        if index in near_frames:
            panel = cv2.resize(frame, (960, 540))
            cv2.rectangle(panel, (0, 0), (959, 60), (25, 25, 25), -1)
            cv2.putText(panel, f'Near-camera sweep: {rows[index]["time_seconds"]:.3f} seconds', (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 1)
            cv2.putText(panel, "Broad blur / frame clipping: no accepted blade-tip coordinate", (12, 50), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 255), 1)
            near_panels[index] = panel
        index += 1
    cap.release()
    if index != len(rows) or len(panels) != len(wanted) or len(near_panels) != len(near_frames):
        raise RuntimeError("Evidence decode does not match the measurement scan")
    ordered = [panels[e["frame"]] for e in selected]
    write_image(output / "fixed_height_validation.jpg",
                np.vstack([np.hstack(ordered[i:i + 4]) for i in range(0, len(ordered), 4)]))
    near = [near_panels[i] for i in sorted(near_panels)]
    write_image(output / "near_camera_limitations.jpg",
                np.vstack([np.hstack(near[:2]), np.hstack(near[2:])]))
    return sensitivity


def position_plot(events: list[dict], output: Path) -> None:
    canvas = np.full((800, 1700, 3), 250, np.uint8)
    palette = {"red": (20, 20, 210), "blue": (210, 80, 20),
               "yellow_after_red": (0, 150, 190), "yellow_after_blue": (120, 110, 0),
               "yellow_unresolved": (180, 180, 180)}
    for x in range(880, 971, 10):
        py = round(690 - (x - 880) * 6)
        cv2.line(canvas, (90, py), (1650, py), (220, 220, 220), 1)
        cv2.putText(canvas, str(x), (30, py + 5), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 0), 1)
    for t in range(0, 171, 10):
        px = round(90 + t * 9)
        cv2.line(canvas, (px, 120), (px, 690), (235, 235, 235), 1)
        cv2.putText(canvas, str(t), (px - 10, 720), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 1)
    for event in events:
        x = event.get("x_at_y260")
        if x is None:
            continue
        center = (round(90 + event["time_seconds"] * 9), round(690 - (x - 880) * 6))
        cv2.circle(canvas, center, 4, palette[event["blade"]], -1)
    cv2.putText(canvas, "Raw image x at y=260 pixels; upper-marker phase (NOT nearest-camera tip)", (70, 40), cv2.FONT_HERSHEY_SIMPLEX, .85, (0, 0, 0), 2)
    for i, (name, color) in enumerate(palette.items()):
        px = 80 + i * 320
        cv2.circle(canvas, (px, 85), 5, color, -1)
        cv2.putText(canvas, name, (px + 12, 90), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 1)
    cv2.putText(canvas, "Video presentation time (seconds); gaps are not interpolated", (450, 770), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 1)
    write_image(output / "blade_positions.jpg", canvas)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {args.video}")
    if (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))) != (1920, 1080):
        raise ValueError("This exploratory detector requires the original 1920x1080 side view")
    rows = []
    timestamps = []
    i = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000
        timestamps.append(t)
        roots = root_candidates(frame)
        sections = blade_sections(frame)
        rows.append({"frame": i, "time_seconds": t, "roots": roots, "sections": sections})
        i += 1
    cap.release()
    if not rows:
        raise RuntimeError("No decoded frames")
    events = fixed_phase_events(rows)
    if not events:
        raise RuntimeError("No accepted blade phases; do not use this clip-specific detector on another camera view")
    with (args.output / "events.json").open("w", encoding="utf-8") as f:
        json.dump(events, f, indent=2, allow_nan=False)
    deltas = np.diff(timestamps)
    summary = {
        "video": str(args.video.resolve()),
        "width_pixels": 1920,
        "height_pixels": 1080,
        "decoded_frames": len(rows),
        "first_timestamp_seconds": timestamps[0],
        "last_timestamp_seconds": timestamps[-1],
        "timestamp_delta_seconds_quantiles": np.quantile(deltas, [0, .1, .5, .9, 1]).tolist(),
        "nonincreasing_timestamps": int(np.count_nonzero(deltas <= 0)),
        "root_colors": dict(Counter(r["color"] for row in rows for r in row["roots"])),
        "phase_event_colors": dict(Counter(event["color"] for event in events)),
        "blade_identities": dict(Counter(event["blade"] for event in events)),
        "method": "HSV connector color supported by cyan fiducial; quadratic upper-marker phase; segmented blade midline at fixed image rows",
        "fixed_rows_pixels": [160, 260, 360],
        "limitations": [
            "Exploratory detector tuned to this camera, clip and resolution; not a validated general tracker.",
            "Fixed image row is not a fixed physical blade radius, blade tip or nearest-camera phase.",
            "Raw image x includes camera/rig movement; no metric calibration or movement correction.",
            "Near-camera sweeps have motion blur and frame clipping; no reliable tip coordinate is reported.",
            "Yellow identities require neighboring red and blue phases; otherwise unresolved.",
            "Black-tip physical identity has not been established.",
            "Fit residual and threshold sensitivity do not establish ground-truth accuracy.",
            "Only accepted phase fits are exported; this is not complete coverage of every revolution.",
        ],
    }
    summary["validation_threshold_sensitivity"] = write_evidence(args.video, args.output, rows, events)
    position_plot(events, args.output)
    for blade in sorted({e["blade"] for e in events}):
        good = [e for e in events if e["blade"] == blade and e.get("x_at_y260") is not None]
        if not good:
            continue
        xs = [e["x_at_y260"] for e in good]
        summary.setdefault("positions_y260", {})[blade] = {
            "accepted_passes": len(good), "min_x_pixels": min(xs),
            "median_x_pixels": float(np.median(xs)), "max_x_pixels": max(xs)}
    with (args.output / "summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, allow_nan=False)
    fields = list(dict.fromkeys(key for event in events for key in event))
    with (args.output / "blade_passes.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(events)
    print(json.dumps({
        "output": str(args.output.resolve()), "decoded_frames": len(rows),
        "accepted_phase_events": len(events),
        "positions_y260": summary["positions_y260"],
    }, indent=2))


if __name__ == "__main__":
    main()
