"""Align a saved experiment's measured motor RPM with visible rotor passages.

Run with uv run --no-sync --with opencv-python-headless python -m
analysis.rotor_blades.video_rpm_alignment <mavlog.json> <video-analysis-directory>.
Supply --measured-ratio with the measured motor-turns/visible-rotor-turn ratio.

RPM messages have no vehicle timestamp: the fitted offset uses journal receipt
time relative to experiment start, not a claimed hardware clock synchronization.
The supplied conversion is independently checked by a free-scale fit; this is
not a mechanical gear calibration.
"""

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class RpmIntegral:
    time: np.ndarray
    rpm: np.ndarray
    turns: np.ndarray

    @classmethod
    def from_samples(cls, time: np.ndarray, rpm: np.ndarray) -> RpmIntegral:
        if len(time) < 2 or time.shape != rpm.shape:
            raise ValueError("Need matching RPM and time arrays with at least two samples")
        if not np.all(np.isfinite(time)) or not np.all(np.isfinite(rpm)) or np.any(rpm < 0):
            raise ValueError("RPM samples must be finite and nonnegative")
        if np.any(np.diff(time) <= 0):
            raise ValueError("RPM receive timestamps must be strictly increasing")
        turns = np.r_[0, np.cumsum((rpm[1:] + rpm[:-1]) / 2 * np.diff(time) / 60)]
        return cls(time, rpm, turns)

    def at(self, query: np.ndarray) -> np.ndarray:
        if not np.all(np.isfinite(query)) or np.any(query < self.time[0]) or np.any(query > self.time[-1]):
            raise ValueError("Cannot integrate outside recorded RPM telemetry")
        index = np.clip(np.searchsorted(self.time, query, side="right") - 1, 0, len(self.time) - 2)
        dt = query - self.time[index]
        slope = (self.rpm[index + 1] - self.rpm[index]) / (self.time[index + 1] - self.time[index])
        return self.turns[index] + (self.rpm[index] * dt + slope * dt ** 2 / 2) / 60

    def between(self, start: np.ndarray, end: np.ndarray, offset: float) -> np.ndarray:
        if np.any(end <= start):
            raise ValueError("RPM integration windows must have positive duration")
        return self.at(end + offset) - self.at(start + offset)


def read_rpm_export(path: Path) -> tuple[dict, RpmIntegral]:
    samples = []
    records = 0
    expected = None
    with path.open(encoding="utf-8") as stream:
        first = next(stream).strip()
        if not first.endswith(',"records":['):
            raise ValueError("Expected the saved LinkHub line-oriented experiment export")
        header = json.loads(first.removesuffix(',"records":[') + "}")
        start = header["experiment"]["started_at_ns"]
        for line in stream:
            line = line.strip()
            if line.startswith('],"record_count":'):
                expected = json.loads("{" + line[2:])["record_count"]
                break
            record = json.loads(line.rstrip(","))
            records += 1
            data = record["data"]
            if (data.get("direction"), data.get("system_id"), data.get("component_id")) != ("rx", 1, 1):
                continue
            if data.get("message_name") == "RPM":
                samples.append(((record["ingest_time_ns"] - start) / 1e9, float(data["fields"]["rpm1"])))
    if expected is None or records != expected:
        raise ValueError(f"Incomplete export: parsed {records} records, metadata says {expected}")
    if len(samples) < 2:
        raise ValueError("No usable RPM.rpm1 stream in the saved experiment")
    values = np.array(samples)
    return header, RpmIntegral.from_samples(values[:, 0], values[:, 1])


def fit_sync(
    trace: RpmIntegral, start: np.ndarray, end: np.ndarray, fixed_ratio: float | None = None,
) -> dict[str, float | int]:
    if fixed_ratio is not None and (not np.isfinite(fixed_ratio) or fixed_ratio <= 0):
        raise ValueError("Measured motor-to-rotor ratio must be finite and positive")
    if len(start) < 10:
        raise ValueError("Need at least ten counting cycles for a timing/scale fit")
    if np.min(start) - 3 < trace.time[0] or np.max(end) + 3 > trace.time[-1]:
        raise ValueError("Fit windows must stay inside telemetry over the whole offset search")
    best = None
    for offset in np.linspace(-3, 3, 601):
        turns = trace.between(start, end, float(offset))
        scale = float(np.mean(turns)) if fixed_ratio is None else fixed_ratio
        loss = float(np.mean((turns - scale) ** 2))
        if best is None or loss < best[0]:
            best = (loss, float(offset), scale)
    assert best is not None
    loss, offset, scale = best
    if offset in (-3, 3):
        raise ValueError("Timing optimum is on the search boundary; alignment is not established")
    return {
        "cycles": len(start), "telemetry_seconds_equals_video_seconds_plus": offset,
        "effective_motor_turns_per_visible_turn": scale,
        "motor_turns_per_cycle_rmse": loss ** .5,
        "relative_cycle_rmse_percent": loss ** .5 / scale * 100,
    }


def cross_validation(trace: RpmIntegral, start: np.ndarray, end: np.ndarray, ratio: float) -> list[dict]:
    split = int(np.argmax(start[1:] - end[:-1])) + 1
    if split < 10 or len(start) - split < 10:
        raise ValueError("Need two separated sets of at least ten cycles for held-out validation")
    groups = ((slice(0, split), slice(split, None)), (slice(split, None), slice(0, split)))
    result = []
    for train, test in groups:
        fit = fit_sync(trace, start[train], end[train], ratio)
        predicted_turns = trace.between(start[test], end[test], float(fit["telemetry_seconds_equals_video_seconds_plus"]))
        residual = predicted_turns / fit["effective_motor_turns_per_visible_turn"] - 1
        result.append({
            "fit": fit, "held_out_cycles": len(predicted_turns),
            "held_out_cycle_rmse_percent": float(np.sqrt(np.mean(residual ** 2)) * 100),
        })
    return result


def write_rows(path: Path, rows: list[dict]) -> None:
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def draw_alignment(trace: RpmIntegral, fit: dict, revolutions: list[dict], output: Path) -> None:
    import cv2

    image = np.full((1050, 1740, 3), 250, np.uint8)
    left, top, width, height = 100, 160, 1560, 450
    offset = fit["telemetry_seconds_equals_video_seconds_plus"]
    ratio = fit["effective_motor_turns_per_visible_turn"]

    def point(time: float, rpm: float) -> tuple[int, int]:
        return round(left + time / 150 * width), round(top + height - rpm / 800 * height)

    for rpm in range(0, 801, 200):
        _, y = point(0, rpm)
        cv2.line(image, (left, y), (left + width, y), (220, 220, 220))
        cv2.putText(image, str(rpm), (40, y + 5), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 0), 1)
    valid = (trace.time - offset >= 0) & (trace.time - offset <= 150)
    raw = np.array([point(float(t - offset), float(rpm)) for t, rpm in zip(trace.time[valid], trace.rpm[valid])], np.int32)
    cv2.polylines(image, [raw], False, (225, 180, 130), 1)
    for revolution in revolutions:
        mid = (revolution["start_seconds"] + revolution["end_seconds"]) / 2
        if revolution["end_seconds"] - revolution["start_seconds"] < 5:
            cv2.circle(image, point(mid, revolution["video_rotor_rpm"] * ratio), 4, (20, 100, 230), -1)
    for time in range(0, 151, 10):
        x, _ = point(time, 0)
        cv2.putText(image, str(time), (x - 10, 640), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 1)
    for normalized in (.95, 1, 1.05, 1.1, 1.2, 1.25):
        y = round(920 - (normalized - .9) / .4 * 180)
        cv2.line(image, (left, y), (left + width, y), (220, 220, 220))
        cv2.putText(image, f"{normalized:.2f}", (30, y + 5), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 0), 1)
    for revolution in revolutions:
        turns = revolution["estimated_visible_turns_from_motor"]
        if turns is None:
            continue
        x = round(left + (revolution["start_seconds"] + revolution["end_seconds"]) / 2 / 150 * width)
        y = round(920 - (turns - .9) / .4 * 180)
        cv2.circle(image, (x, y), 4, (180, 70, 20), -1)
    for text, y, scale in (
        ("Measured motor RPM aligned to the rotor video", 40, 1),
        (f"Telemetry experiment time = video time + {offset:.2f} seconds", 85, .75),
        (f"Supplied measured motor / visible rotor conversion = {ratio:.3f}", 125, .7),
        ("Blue: logged motor RPM. Orange: full-turn video RPM multiplied by supplied conversion.", 685, .65),
        ("Motor-integrated turns / supplied conversion per visually counted revolution (ideal = 1)", 730, .65),
        ("Near-stop/restart is an outlier; final video cycle is outside complete telemetry coverage.", 985, .65),
        ("RPM has no vehicle timestamp: alignment includes receipt/camera/filter latency.", 1020, .6),
    ):
        cv2.putText(image, text, (90, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 2 if y == 40 else 1)
    if not cv2.imwrite(str(output), image):
        raise RuntimeError(f"Cannot write {output}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mavlog", type=Path)
    parser.add_argument("analysis_directory", type=Path)
    parser.add_argument("--measured-ratio", required=True, type=float)
    args = parser.parse_args()
    header, trace = read_rpm_export(args.mavlog)
    directory = args.analysis_directory
    visits = json.loads((directory / "revolution_count_visits.json").read_text(encoding="utf-8"))["blue"]
    start = np.array([visit["time_seconds"] for visit in visits[:-1]])
    end = np.array([visit["time_seconds"] for visit in visits[1:]])
    eligible = ((end - start >= .5) & (end - start <= 2.5)
                & (start - 3 >= trace.time[0]) & (end + 3 <= trace.time[-1]))
    free_fit = fit_sync(trace, start[eligible], end[eligible])
    fit = fit_sync(trace, start[eligible], end[eligible], args.measured_ratio)
    validation = cross_validation(trace, start[eligible], end[eligible], args.measured_ratio)
    offset = float(fit["telemetry_seconds_equals_video_seconds_plus"])
    ratio = float(fit["effective_motor_turns_per_visible_turn"])
    revolutions = []
    for i, (left, right) in enumerate(zip(start, end)):
        covered = left + offset >= trace.time[0] and right + offset <= trace.time[-1]
        turns = float(trace.between(np.array([left]), np.array([right]), offset)[0]) if covered else None
        revolutions.append({
            "revolution": i + 1, "start_seconds": float(left), "end_seconds": float(right),
            "video_rotor_rpm": float(60 / (right - left)), "full_rpm_telemetry_coverage": bool(covered),
            "integrated_motor_turns": turns,
            "mean_recorded_motor_rpm": 60 * turns / (right - left) if turns is not None else None,
            "estimated_visible_turns_from_motor": turns / ratio if turns is not None else None,
        })
    with (directory / "speed_dispersion_cycles.csv").open(newline="", encoding="utf-8") as stream:
        dispersion = list(csv.DictReader(stream))
    sensor_dispersion = []
    for row in dispersion:
        if row["used_in_fit"] != "True":
            continue
        left, right = float(row["start_seconds"]), float(row["end_seconds"])
        turns = float(trace.between(np.array([left]), np.array([right]), offset)[0])
        sensor_dispersion.append({
            "video_start_seconds": left, "video_end_seconds": right,
            "mean_recorded_motor_rpm": 60 * turns / (right - left),
            "spread_y260_pixels": float(row["spread_y260_pixels"]),
        })
    x = np.array([row["mean_recorded_motor_rpm"] for row in sensor_dispersion])
    y = np.array([row["spread_y260_pixels"] for row in sensor_dispersion])
    slope, intercept = np.polyfit(x ** 2, y, 1)
    predicted = slope * x ** 2 + intercept
    covered = [r for r in revolutions if r["full_rpm_telemetry_coverage"]]
    consistent = [r for r in covered if abs(r["estimated_visible_turns_from_motor"] - 1) <= .05]
    report = {
        "source_mavlog": str(args.mavlog.resolve()), "experiment": header["experiment"]["id"],
        "rpm_samples": len(trace.time), "rpm_channel": "MAVLink RPM.rpm1 from system 1, component 1",
        "motor_rpm_min": float(trace.rpm.min()), "motor_rpm_max": float(trace.rpm.max()),
        "telemetry_receive_gap_seconds_max": float(np.max(np.diff(trace.time))),
        "fit": fit, "conversion_source": "user-supplied measured motor-turns/visible-rotor-turn conversion",
        "independent_free_scale_fit": free_fit, "held_out_validation": validation,
        "telemetry_overlap_video_seconds": [float(trace.time[0] - offset), float(trace.time[-1] - offset)],
        "fully_covered_video_revolutions": len(covered),
        "revolutions_matching_one_turn_within_five_percent": len(consistent),
        "flagged_revolutions": [r for r in revolutions if not r["full_rpm_telemetry_coverage"]
                               or abs(r["estimated_visible_turns_from_motor"] - 1) > .05],
        "sensor_speed_dispersion_fit": {
            "cycles": len(sensor_dispersion), "squared_motor_rpm_coefficient": float(slope),
            "intercept_pixels": float(intercept),
            "r_squared": float(1 - np.sum((y - predicted) ** 2) / np.sum((y - y.mean()) ** 2)),
            "residual_rmse_pixels": float(np.sqrt(np.mean((y - predicted) ** 2))),
            "mean_motor_rpm_range": [float(x.min()), float(x.max())],
        },
        "caveats": [
            "Measured RPM is motor shaft RPM after ArduPilot's configured pole conversion, not independent absolute rotor RPM.",
            "The supplied measured conversion is used as given; the independent free-scale fit is a consistency check, not a mechanical calibration.",
            "A constant signal-alignment offset is fitted, not an absolute camera UTC timestamp.",
            "Motor RPM is nonnegative; integrating travel across a stop/restart need not represent net blade rotation.",
            "No RPM extrapolation beyond the saved journal window is performed.",
            "Sensor alignment validates counted turns but does not recover rejected blade-position fits.",
        ],
    }
    write_rows(directory / "telemetry_aligned_revolutions.csv", revolutions)
    write_rows(directory / "telemetry_speed_dispersion.csv", sensor_dispersion)
    write_rows(directory / "video_aligned_rpm.csv", [
        {"experiment_receive_seconds": float(time), "video_seconds": float(time - offset),
         "motor_rpm": float(rpm), "rotor_rpm_from_supplied_conversion": float(rpm / ratio)}
        for time, rpm in zip(trace.time, trace.rpm)
    ])
    (directory / "rpm_video_alignment.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    draw_alignment(trace, fit, revolutions, directory / "rpm_video_alignment.jpg")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
