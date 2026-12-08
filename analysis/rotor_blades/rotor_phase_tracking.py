"""Compare telemetry-guided blade passages with an existing video baseline.

Run with uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.rotor_phase_tracking <video> <baseline-analysis-directory>.

Colored-root excursions independently bracket revolutions. Within each valid
revolution, integrated motor RPM supplies phase progression; the observed
endpoints correct phase drift. A sinusoid fitted to observed cyan markers
refines the predicted passage. Predictions alone never become measurements.
Original segmentation, marker-residual and position-bracketing gates remain.
Rejected proposals and the unchanged baseline remain available for comparison.
"""

import argparse
import bisect
import csv
import json
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from analysis.rotor_blades.blade_rpm_response import BLADES, correlate_events, draw_curves, draw_response, fit_blade_curve
from analysis.rotor_blades.rotor_video import DECEMBER_SIDE_VIEW, ORIGINAL_SIDE_VIEW, ViewGeometry, blade_sections, measure_event, measure_root_reference, root_candidates, root_in_column, write_image
from analysis.rotor_blades.video_rpm_alignment import RpmIntegral, write_rows


SLOTS = (("blue", "blue"), ("yellow", "yellow_after_blue"), ("red", "red"), ("yellow", "yellow_after_red"))


def scan_video(video: Path, cache: Path, geometry: ViewGeometry) -> list[dict]:
    extraction_geometry = asdict(geometry)
    extraction_geometry.pop("root_x_range")
    fingerprint = {
        "video": str(video.resolve()), "size": video.stat().st_size,
        "mtime_ns": video.stat().st_mtime_ns, "geometry": extraction_geometry,
    }
    fingerprint = json.loads(json.dumps(fingerprint))
    if cache.exists():
        with cache.open(encoding="utf-8") as stream:
            if json.loads(next(stream)) != fingerprint:
                raise ValueError(f"Stale frame-feature cache: remove only {cache} before rescanning")
            return [json.loads(line) for line in stream]
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open {video}")
    rows = []
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            time = capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if not np.isfinite(time) or (rows and time <= rows[-1]["time_seconds"]):
                raise ValueError("Video presentation timestamps must be finite and strictly increasing")
            if geometry.root_roi[2] > frame.shape[1] or geometry.root_roi[3] > frame.shape[0]:
                raise ValueError("Root geometry exceeds the actual video dimensions")
            rows.append({
                "frame": len(rows), "time_seconds": time,
                "roots": root_candidates(frame, geometry),
                "sections": blade_sections(frame, geometry=geometry),
            })
    finally:
        capture.release()
    if not rows:
        raise ValueError(f"No decoded frames in {video}")
    cache.parent.mkdir(parents=True, exist_ok=True)
    with cache.open("w", encoding="utf-8") as stream:
        stream.write(json.dumps(fingerprint) + "\n")
        for row in rows:
            stream.write(json.dumps(row, allow_nan=False) + "\n")
    return rows


def anchored_phase(trace: RpmIntegral, anchors: np.ndarray, query: np.ndarray, ratio: float) -> tuple[np.ndarray, list[dict]]:
    if len(anchors) < 2 or np.any(np.diff(anchors) <= 0):
        raise ValueError("Need strictly increasing independent blue-passage anchors")
    if not np.isfinite(ratio) or ratio <= 0:
        raise ValueError("Motor-to-visible-turn conversion must be positive")
    phase = np.full(query.shape, np.nan)
    cycles = []
    for i, (start, end) in enumerate(zip(anchors, anchors[1:])):
        covered = start >= trace.time[0] and end <= trace.time[-1]
        turns = float(trace.between(np.array([start]), np.array([end]), 0)[0]) if covered else None
        consistent = covered and turns is not None and abs(turns / ratio - 1) <= .05
        cycles.append({
            "revolution": i + 1, "start_seconds": float(start), "end_seconds": float(end),
            "motor_turns": turns, "phase_eligible": bool(consistent),
            "reason": "" if consistent else ("motor_turn_disagreement" if covered else "incomplete_rpm_coverage"),
        })
        if not consistent:
            continue
        selected = (query >= start) & (query <= end)
        phase[selected] = i + (trace.at(query[selected]) - trace.at(np.array([start]))[0]) / turns
    return phase, cycles


def fit_marker_phase(phase: np.ndarray, y: np.ndarray) -> dict[str, float] | None:
    if len(phase) < 5 or not np.all(np.isfinite(phase)) or not np.all(np.isfinite(y)):
        return None
    angle = 2 * np.pi * phase
    matrix = np.column_stack((np.ones(len(angle)), np.cos(angle), np.sin(angle)))
    coefficients, _, rank, _ = np.linalg.lstsq(matrix, y, rcond=None)
    if rank != 3:
        return None
    mean, cosine, sine = coefficients
    delta = float(np.arctan2(-sine, -cosine) / (2 * np.pi))
    residual = float(np.sqrt(np.mean((matrix @ coefficients - y) ** 2)))
    if not phase.min() < delta < phase.max() or residual > 2:
        return None
    return {"delta_turns": delta, "rmse_pixels": residual,
            "minimum_y": float(mean - np.hypot(cosine, sine))}


def guided_events(rows: list[dict], phase: np.ndarray, cycles: list[dict], geometry: ViewGeometry) -> tuple[list[dict], list[dict]]:
    events, proposals = [], []
    times = np.array([row["time_seconds"] for row in rows])
    for cycle in cycles:
        if not cycle["phase_eligible"]:
            continue
        base = cycle["revolution"] - 1
        for slot, (color, blade) in enumerate(SLOTS):
            target = base + slot / 4
            nearby = np.flatnonzero(np.isfinite(phase) & (np.abs(phase - target) <= .18))
            proposal = {"revolution": base + 1, "blade": blade, "phase_turns": target}
            proposals.append(proposal)
            if len(nearby) < 6:
                proposal["rejection"] = "insufficient_phase_bracketing"
                continue
            predicted = float(np.interp(target, phase[nearby], times[nearby]))
            samples = []
            for index in nearby:
                candidates = [root for root in rows[index]["roots"] if root["color"] == color
                              and root["area"] >= 65 and root["cyan_supported"]
                              and root_in_column(root, geometry)
                              and geometry.root_y_range[0] <= root["y"] <= geometry.root_y_range[1]]
                if candidates:
                    root = min(candidates, key=lambda candidate: candidate["marker"][1])
                    samples.append((phase[index] - target, root["marker"][1], times[index]))
            proposal["predicted_seconds"] = predicted
            if len(samples) < 6:
                proposal["rejection"] = "insufficient_observed_cyan_markers"
                continue
            values = np.array(samples)
            values = values[(np.abs(values[:, 0]) <= .08) & (np.abs(values[:, 2] - predicted) <= .1)]
            if len(values) < 5:
                proposal["rejection"] = "insufficient_local_marker_samples"
                continue
            fit = fit_marker_phase(values[:, 0], values[:, 1])
            if fit is None:
                proposal["rejection"] = "marker_fit_quality_or_bracketing"
                continue
            refined = float(np.interp(target + fit["delta_turns"], phase[nearby], times[nearby]))
            if abs(refined - predicted) > .06 or not values[0, 2] < refined < values[-1, 2]:
                proposal["rejection"] = "excess_phase_correction_or_unbracketed"
                continue
            event = {
                "color": color, "blade": blade, "time_seconds": refined,
                "frame": int(np.argmin(np.abs(times - refined))),
                "revolution": base + 1, "predicted_seconds": predicted,
                "root_y_fit_rmse_pixels": fit["rmse_pixels"], "root_y": fit["minimum_y"],
                "phase_correction_turns": fit["delta_turns"], "marker_samples": len(values),
                "method": "telemetry_phase_and_observed_marker_sinusoid",
            }
            measure_event(event, rows, geometry)
            proposal["rejection"] = "" if any(event.get(f"x_at_y{height}") is not None for height in geometry.heights) else "no_bracketed_blade_position"
            events.append(event)
    events.sort(key=lambda event: event["time_seconds"])
    return events, proposals


def assign_baseline(events: list[dict], anchors: np.ndarray) -> dict[tuple[int, str], dict]:
    assigned = {}
    for original in events:
        event = dict(original)
        time = event["time_seconds"]
        if event["color"] == "blue":
            index = int(np.argmin(np.abs(anchors - time)))
            if abs(anchors[index] - time) > .15:
                raise ValueError("Baseline blue event has no independent passage witness")
            blade = "blue"
        else:
            index = bisect.bisect_right(anchors, time) - 1
            if not 0 <= index < len(anchors) - 1:
                continue
            fraction = (time - anchors[index]) / (anchors[index + 1] - anchors[index])
            blade = "red" if event["color"] == "red" else ("yellow_after_blue" if fraction < .5 else "yellow_after_red")
        if index >= len(anchors) - 1:
            continue
        key = (index + 1, blade)
        if key in assigned:
            raise ValueError(f"Duplicate baseline passage {key}")
        event["revolution"] = index + 1
        event["method"] = "unchanged_baseline"
        assigned[key] = event
    return assigned


def coverage(events: dict[tuple[int, str], dict], count: int, heights: tuple[int, ...]) -> dict:
    result = {}
    for label, selected_heights in (("any_row", heights), ("primary_row", (heights[1],))):
        counts = [
            sum(any(event.get(f"x_at_y{height}") is not None for height in selected_heights)
                for (number, _), event in events.items() if number == revolution)
            for revolution in range(1, count + 1)
        ]
        result[label] = {
            "revolutions": count, "blade_passes": sum(counts), "expected_passes": count * 4,
            "pass_capture_percent": sum(counts) / (count * 4) * 100,
            "any_position_revolutions": sum(value > 0 for value in counts),
            "all_four_revolutions": sum(value == 4 for value in counts),
            "histogram": dict(Counter(counts)),
        }
    return result


def write_validation(video: Path, rows: list[dict], events: list[dict], output: Path, geometry: ViewGeometry) -> None:
    if not events:
        raise ValueError("Need actual recovered measurements for validation")
    selected = [events[index] for index in np.unique(np.linspace(0, len(events) - 1, min(12, len(events))).astype(int))]
    wanted = {event["frame"] for event in selected}
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open validation video {video}")
    panels = {}
    index = 0
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            if index in wanted:
                panels[index] = frame
            index += 1
    finally:
        capture.release()
    if wanted != set(panels):
        raise ValueError("Validation frames missing from sequential video decode")
    tiles = []
    for event in selected:
        frame = panels[event["frame"]].copy()
        for height in geometry.heights:
            x = event.get(f"x_at_y{height}")
            if x is not None:
                cv2.line(frame, (round(x) - 25, height), (round(x) + 25, height), (0, 255, 0), 2)
                cv2.circle(frame, (round(x), height), 7, (0, 0, 255), 2)
        left, right = geometry.blade_x_range[0] - 130, geometry.blade_x_range[1] + 80
        tile = frame[:geometry.root_roi[3] + 100, max(0, left):min(frame.shape[1], right)]
        tile = cv2.resize(tile, (450, 730))
        cv2.rectangle(tile, (0, 0), (449, 100), (25, 25, 25), -1)
        for text, y in ((event["blade"], 25),
                        (f'target {event["time_seconds"]:.3f} seconds', 52),
                        (f'frame {rows[event["frame"]]["time_seconds"]:.3f} seconds', 76),
                        ("cross = interpolated position", 96)):
            cv2.putText(tile, text, (7, y), cv2.FONT_HERSHEY_SIMPLEX, .49, (255, 255, 255), 1)
        tiles.append(tile)
    while len(tiles) % 4:
        tiles.append(np.full_like(tiles[0], 250))
    write_image(output, np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("baseline_directory", type=Path)
    parser.add_argument("--camera", choices=("november-side", "december-side"), default="november-side")
    parser.add_argument("--features", type=Path)
    args = parser.parse_args()
    directory = args.baseline_directory
    output = directory / "phase_guided"
    output.mkdir(parents=True, exist_ok=True)
    geometry = ORIGINAL_SIDE_VIEW if args.camera == "november-side" else DECEMBER_SIDE_VIEW
    rows = scan_video(args.video, args.features or output / "frame_features.jsonl", geometry)
    alignment = json.loads((directory / "rpm_video_alignment.json").read_text(encoding="utf-8"))
    ratio = alignment["fit"]["effective_motor_turns_per_visible_turn"]
    with (directory / "video_aligned_rpm.csv").open(newline="", encoding="utf-8") as stream:
        samples = list(csv.DictReader(stream))
    trace = RpmIntegral.from_samples(np.array([float(sample["video_seconds"]) for sample in samples]),
                                     np.array([float(sample["motor_rpm"]) for sample in samples]))
    visits = json.loads((directory / "revolution_count_visits.json").read_text(encoding="utf-8"))
    anchors = np.array([visit["time_seconds"] for visit in visits["blue"]])
    phase, cycles = anchored_phase(trace, anchors, np.array([row["time_seconds"] for row in rows]), ratio)
    guided, proposals = guided_events(rows, phase, cycles, geometry)
    baseline = assign_baseline(json.loads((directory / "events.json").read_text(encoding="utf-8")), anchors)
    guided_by_slot = {(event["revolution"], event["blade"]): event for event in guided}
    merged = {key: dict(event) for key, event in baseline.items()}
    recovered, agreement = [], []
    for key, event in guided_by_slot.items():
        old = baseline.get(key)
        heights = geometry.heights
        old_count = sum(old.get(f"x_at_y{height}") is not None for height in heights) if old else 0
        new_count = sum(event.get(f"x_at_y{height}") is not None for height in heights)
        if event.get("x_at_y260") is not None and old and old.get("x_at_y260") is not None:
            agreement.append({"revolution": key[0], "blade": key[1],
                              "time_difference_seconds": event["time_seconds"] - old["time_seconds"],
                              "x_difference_pixels": event["x_at_y260"] - old["x_at_y260"]})
        old_heights = {height for height in heights if old and old.get(f"x_at_y{height}") is not None}
        new_heights = {height for height in heights if event.get(f"x_at_y{height}") is not None}
        if new_count > old_count and new_heights > old_heights:
            merged[key] = event
            recovered.append(event)
    # Resolve an existing yellow observation only when locally anchored telemetry
    # independently places it close to the matching quarter-turn phase.
    for (number, blade), event in merged.items():
        if event["blade"] != "yellow_unresolved" or not cycles[number - 1]["phase_eligible"]:
            continue
        start, end = anchors[number - 1:number + 1]
        fraction = float(trace.between(np.array([start]), np.array([event["time_seconds"]]), 0)[0]
                         / trace.between(np.array([start]), np.array([end]), 0)[0])
        target = .25 if blade == "yellow_after_blue" else .75
        if abs(fraction - target) <= .08:
            event["blade"] = blade
            event["identity_method"] = "locally_anchored_motor_phase"
    merged_events = sorted(merged.values(), key=lambda event: event["time_seconds"])
    for event in merged_events:
        event["rpm_phase_eligible"] = cycles[event["revolution"] - 1]["phase_eligible"]
        measure_root_reference(event, rows, geometry)
    report = {
        "decoded_frames": len(rows), "independent_revolutions": len(cycles),
        "phase_eligible_revolutions": sum(cycle["phase_eligible"] for cycle in cycles),
        "baseline": coverage(baseline, len(cycles), geometry.heights),
        "guided_alone": coverage(guided_by_slot, len(cycles), geometry.heights),
        "baseline_plus_guided": coverage(merged, len(cycles), geometry.heights),
        "recovered_passages": len(recovered),
        "newly_measured_passages_any_row": (
            coverage(merged, len(cycles), geometry.heights)["any_row"]["blade_passes"]
            - coverage(baseline, len(cycles), geometry.heights)["any_row"]["blade_passes"]
        ),
        "baseline_identified_y260_positions": sum(event.get("x_at_y260") is not None and event["blade"] in BLADES
                                                  for event in baseline.values()),
        "proposal_rejections": dict(Counter(proposal["rejection"] for proposal in proposals)),
        "overlap_comparison_count": len(agreement),
        "overlap_median_absolute_x_difference_pixels": float(np.median([abs(row["x_difference_pixels"]) for row in agreement])) if agreement else None,
        "overlap_p95_absolute_x_difference_pixels": float(np.percentile([abs(row["x_difference_pixels"]) for row in agreement], 95)) if agreement else None,
        "identified_y260_positions": sum(event.get("x_at_y260") is not None and event["blade"] in BLADES for event in merged_events),
        "limitations": [
            "The union retains baseline measurements unless a guided passage adds more measured image rows.",
            "Coverage is measured against independent blue excursions, not manually certified ground truth.",
            "Motor phase is locally normalized to independent blue passages; not an absolute telemetry-only angle measurement.",
            "Stop/restart motor-turn disagreement and incomplete final telemetry are not extrapolated.",
            "Marker groups need six observations; the local sinusoid needs five within 0.1 seconds and 0.08 turns of prediction. RMS remains at most two pixels.",
            "Position segmentation, three-sample bracketing and 0.065-second windows are unchanged.",
            "Agreement with baseline is a consistency check, not an absolute accuracy or uncertainty bound.",
        ],
    }
    for name, value in (("events.json", merged_events), ("guided_events.json", guided), ("comparison.json", report)):
        (output / name).write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
    write_rows(output / "proposals.csv", proposals)
    write_rows(output / "phase_cycles.csv", cycles)
    write_rows(output / "baseline_agreement.csv", agreement)
    if recovered:
        write_validation(args.video, rows, recovered, output / "recovered_validation.jpg", geometry)
    restart = float((anchors[np.argmax(np.diff(anchors))] + anchors[np.argmax(np.diff(anchors)) + 1]) / 2)
    mapped = correlate_events(merged_events, trace, ratio, restart)
    draw_response(mapped, ratio, output / "blade_positions_vs_rpm.png")
    models = {blade: fit_blade_curve([row for row in mapped if row["blade"] == blade]) for blade in BLADES}
    draw_curves(mapped, models, ratio, output / "blade_rpm_curves.png")
    write_rows(output / "blade_positions.csv", mapped)
    write_rows(output / "curve_fits.csv", [{"blade": blade, **model} for blade, model in models.items()])
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
