"""Prepare side-camera experiments for the validated phase-guided tracker.

Run with uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.rotor_experiment_maps <experiment-directory-name>.

Consumes verified compact telemetry from analysis.rotor_blades.experiment_inventory and
camera-specific frame features. Broad timing search tolerates unknown camera
epochs and incomplete/manual turns. Refinement uses only independently counted
single turns consistent with measured RPM. Timing is a fitted signal offset,
not absolute camera synchronization. No video or original telemetry is changed.
"""

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

from analysis.rotor_blades.rotor_phase_tracking import scan_video
from analysis.rotor_blades.rotor_video import DECEMBER_SIDE_VIEW, connector_visits, fixed_phase_events
from analysis.rotor_blades.video_rpm_alignment import RpmIntegral, fit_sync, write_rows


def fit_recorded_sync(trace: RpmIntegral, anchors: np.ndarray, ratio: float) -> dict:
    start, end = anchors[:-1], anchors[1:]
    valid_duration = (end - start >= .4) & (end - start <= 6)
    start, end = start[valid_duration], end[valid_duration]
    if len(start) < 10:
        raise ValueError("Need at least ten independently bracketed rotations")
    losses = []
    offsets = np.linspace(-120, 120, 961)
    for offset in offsets:
        covered = (start + offset >= trace.time[0]) & (end + offset <= trace.time[-1])
        errors = np.full(len(start), .5)
        if covered.any():
            turns = trace.between(start[covered], end[covered], float(offset))
            errors[covered] = np.minimum(np.abs(turns / ratio - 1), .5)
        losses.append(float(np.mean(errors ** 2)))
    index = int(np.argmin(losses))
    if index in (0, len(offsets) - 1):
        raise ValueError("Timing search optimum is on its boundary")
    base = float(offsets[index])
    covered = (start + base - 3 >= trace.time[0]) & (end + base + 3 <= trace.time[-1])
    errors = np.full(len(start), np.inf)
    errors[covered] = np.abs(trace.between(start[covered], end[covered], base) / ratio - 1)
    healthy = errors <= .1
    fit = fit_sync(trace, start[healthy] + base, end[healthy] + base, ratio)
    fit["telemetry_seconds_equals_video_seconds_plus"] += base
    if fit["relative_cycle_rmse_percent"] > 5:
        raise ValueError(f"RPM/video alignment exceeds the five-percent quality gate: {fit}")
    free = fit_sync(trace, start[healthy] + base, end[healthy] + base)
    free["telemetry_seconds_equals_video_seconds_plus"] += base
    return {
        "fit": fit, "independent_free_scale_fit": free,
        "timing_search": {
            "offset_min_seconds": -120, "offset_max_seconds": 120,
            "coarse_step_seconds": .25, "coarse_best_offset_seconds": base,
            "all_independent_intervals": len(start), "consistent_refinement_intervals": int(healthy.sum()),
            "objective": "Mean squared per-turn error capped at 0.5 turns; uncovered intervals incur the cap, not extrapolated RPM.",
            "profile": [{"offset_seconds": float(offset), "loss": loss} for offset, loss in zip(offsets, losses)],
        },
    }


def compact_rpm(path: Path) -> RpmIntegral:
    with path.open(newline="", encoding="utf-8") as stream:
        samples = [(float(row["experiment_receipt_elapsed_s"]), float(row["motor_rpm"]))
                   for row in csv.DictReader(stream) if row["motor_rpm"]]
    values = np.array(samples)
    if not len(values):
        raise ValueError(f"No recorded RPM in {path}")
    return RpmIntegral.from_samples(values[:, 0], values[:, 1])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment_name")
    args = parser.parse_args()
    inventory = json.loads(Path(r"videoanalysis\inventory\inventory.json").read_text(encoding="utf-8"))
    experiment = next(item for item in inventory["experiments"] if Path(item["path"]).name == args.experiment_name)
    video_record = next(item for item in experiment["videos"] if item["camera_view"] == "side_edge_on")
    video = Path(video_record["path"])
    directory = Path(r"videoanalysis\results") / (args.experiment_name + "_sideview")
    directory.mkdir(parents=True, exist_ok=True)
    rows = scan_video(video, directory / "frame_features.jsonl", DECEMBER_SIDE_VIEW)
    visits = {color: connector_visits(rows, color, DECEMBER_SIDE_VIEW, (370, 465)) for color in ("blue", "red")}
    events = fixed_phase_events(rows, DECEMBER_SIDE_VIEW)
    if len(visits["blue"]) < 11:
        raise ValueError("This video does not have ten independently bracketed rotations")
    trace = compact_rpm(Path(r"videoanalysis\inventory") / args.experiment_name / "telemetry.csv")
    anchors = np.array([visit["time_seconds"] for visit in visits["blue"]])
    alignment = fit_recorded_sync(trace, anchors, 10.88)
    initial_visits = {color: len(values) for color, values in visits.items()}
    bridging = []
    initial_offset = alignment["fit"]["telemetry_seconds_equals_video_seconds_plus"]

    def can_bridge_gap(start: float, end: float) -> bool:
        if end - start > .5 or start + initial_offset < trace.time[0] or end + initial_offset > trace.time[-1]:
            return False
        turns = float(trace.between(np.array([start]), np.array([end]), initial_offset)[0] / 10.88)
        if 0 < turns <= .22:
            bridging.append({"start_video_seconds": start, "end_video_seconds": end, "motor_implied_rotor_turns": turns})
            return True
        return False

    visits = {color: connector_visits(rows, color, DECEMBER_SIDE_VIEW, (370, 465), can_bridge_gap)
              for color in ("blue", "red")}
    anchors = np.array([visit["time_seconds"] for visit in visits["blue"]])
    alignment = fit_recorded_sync(trace, anchors, 10.88)
    alignment.update({
        "motor_to_rotor_ratio_source": "user-supplied 10.88; free-scale fit is a consistency check",
        "source_video": str(video.resolve()), "rpm_samples": len(trace.time),
        "raw_motor_rpm_max": float(trace.rpm.max()), "motor_rpm_samples_above_2000": int((trace.rpm > 2000).sum()),
        "raw_rpm_filtering": "None; inconsistent complete turns are excluded from phase refinement and explicitly flagged.",
        "counter_before_occlusion_bridging": initial_visits,
        "counter_after_occlusion_bridging": {color: len(values) for color, values in visits.items()},
        "counter_bridging": "Only observed color groups are joined: gap <=0.5 seconds and motor-implied phase <=0.22 turns. Six observed points and >=20-pixel rise on both sides remain required.",
    })
    write_rows(directory / "counter_bridging.csv", bridging)
    offset = alignment["fit"]["telemetry_seconds_equals_video_seconds_plus"]
    for name, value in (("rpm_video_alignment.json", alignment), ("revolution_count_visits.json", visits), ("events.json", events)):
        (directory / name).write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
    write_rows(directory / "video_aligned_rpm.csv", [
        {"experiment_receive_seconds": float(time), "video_seconds": float(time - offset),
         "motor_rpm": float(rpm), "rotor_rpm_from_supplied_conversion": float(rpm / 10.88)}
        for time, rpm in zip(trace.time, trace.rpm)
    ])
    print(json.dumps({key: value for key, value in alignment.items() if key != "timing_search"}, indent=2), flush=True)
    subprocess.run([sys.executable, "-m", "analysis.rotor_blades.rotor_phase_tracking", str(video), str(directory),
                    "--camera", "december-side", "--features", str(directory / "frame_features.jsonl")], check=True)


if __name__ == "__main__":
    main()
