"""Re-decode accepted passages and vary segmentation without changing phase.

The three prespecified white/wood thresholds test image-processing robustness,
not absolute physical accuracy. Every original accepted primary-row position
is audited, including visibility failures under a perturbed threshold.
"""

import argparse
import bisect
import json
from pathlib import Path

import cv2
import numpy as np

from analysis.rotor_blades.rotor_video import DECEMBER_SIDE_VIEW, ORIGINAL_SIDE_VIEW, blade_sections, measure_event
from analysis.rotor_blades.video_rpm_alignment import write_rows


VARIANTS = ((200, 25), (215, 35), (230, 45))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("analysis_directory", type=Path)
    parser.add_argument("--camera", choices=("november-side", "december-side"), required=True)
    args = parser.parse_args()
    geometry = ORIGINAL_SIDE_VIEW if args.camera == "november-side" else DECEMBER_SIDE_VIEW
    directory = args.analysis_directory
    events = [event for event in json.loads((directory / "phase_guided" / "events.json").read_text())
              if event["x_at_y260"] is not None]
    if not events:
        raise ValueError("No accepted primary-row positions to validate")
    times = [event["time_seconds"] for event in events]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Event times must increase strictly")
    observations: dict[tuple[int, int], list[dict]] = {variant: [] for variant in VARIANTS}
    capture = cv2.VideoCapture(str(args.video))
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open {args.video}")
    frame_count = 0
    previous_time = -1.
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            time = capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if not np.isfinite(time) or time <= previous_time:
                raise ValueError("Decoded presentation timestamps do not increase")
            previous_time = time
            frame_count += 1
            index = bisect.bisect_left(times, time)
            near = any(0 <= candidate < len(times) and abs(times[candidate] - time) <= .066
                       for candidate in (index - 1, index))
            if near:
                for variant in VARIANTS:
                    observations[variant].append({
                        "time_seconds": time,
                        "sections": blade_sections(frame, *variant, geometry=geometry),
                    })
    finally:
        capture.release()
    rows = []
    for event in events:
        row = {"video_seconds": event["time_seconds"], "blade": event["blade"],
               "original_x_pixels": event["x_at_y260"], "revolution": event.get("revolution")}
        values = []
        for variant in VARIANTS:
            measured = {"time_seconds": event["time_seconds"]}
            measure_event(measured, observations[variant], geometry)
            value = measured["x_at_y260"]
            row[f"x_white{variant[0]}_wood{variant[1]}"] = value
            if value is not None:
                values.append(value)
            if variant == (215, 35) and (value is None or abs(value - event["x_at_y260"]) > 1e-6):
                raise AssertionError(f"Original segmentation could not be reproduced: {row}")
        row["threshold_variants_survived"] = len(values)
        row["threshold_position_range_pixels"] = max(values) - min(values)
        row["threshold_robust_within_two_pixels"] = len(values) == 3 and row["threshold_position_range_pixels"] <= 2
        rows.append(row)
    ranges = [row["threshold_position_range_pixels"] for row in rows if row["threshold_variants_survived"] == 3]
    report = {
        "video": str(args.video.resolve()), "decoded_frames": frame_count, "primary_row_positions": len(rows),
        "threshold_variants": [{"white_value_min": w, "wood_saturation_min": s} for w, s in VARIANTS],
        "all_variants_survived": len(ranges),
        "all_variants_within_two_pixels": sum(row["threshold_robust_within_two_pixels"] for row in rows),
        "position_range_median_pixels": float(np.median(ranges)) if ranges else None,
        "position_range_p95_pixels": float(np.percentile(ranges, 95)) if ranges else None,
        "position_range_max_pixels": max(ranges) if ranges else None,
        "baseline_reproduction": "Every accepted original primary-row position reproduced within 0.000001 pixels.",
        "interpretation": "Threshold robustness, not ground-truth accuracy. Phase, perspective, identity and visibility bias are not validated by this check.",
    }
    write_rows(directory / "threshold_sensitivity.csv", rows)
    (directory / "threshold_sensitivity.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
