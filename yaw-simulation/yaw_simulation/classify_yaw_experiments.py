"""Classify saved bench experiments and test attitude-mismatch associations offline.

Run from the repository root with ``uv run --directory yaw-simulation python -m
yaw_simulation.classify_yaw_experiments``. Writes local JSON/HTML evidence to tmp.
No vehicle connection, parameter changes, or source-artifact modifications.
"""

from __future__ import annotations

import html
import json
import math
import subprocess
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from pymavlink import DFReader
from scipy import signal
from scipy.spatial.transform import Rotation

from analysis.analyze_motor_sessions import (
    VehicleClock,
    analyze_session,
    vehicle_time_s,
)
from analysis.linkhub_journal import _linkhub_binary, cursor_sequence
from yaw_simulation import REPO_ROOT as ROOT

EXPERIMENTS = ROOT / "simulation" / "logs" / "linkhub" / "experiments"
OUTPUT = ROOT / "tmp" / "yaw-experiment-classification"
PARAMETERS = (
    "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D", "ATC_RAT_YAW_FF",
    "ATC_ANG_YAW_P", "RAWES_YFF_TAU", "RAWES_YAW_SLP", "INS_GYRO_FILTER",
    "INS_HNTCH_ENABLE", "INS_HNTC2_ENABLE", "LOG_BITMASK",
    "INS_LOG_BAT_MASK", "INS_RAW_LOG_OPT", "AHRS_ORIENTATION",
)


def stats(values: list[float] | np.ndarray) -> dict:
    a = np.asarray(values, dtype=float)
    if not len(a):
        return {"n": 0}
    if not np.all(np.isfinite(a)):
        raise ValueError("Non-finite measurement in analysis")
    return {
        "n": len(a), "mean": float(a.mean()), "std": float(a.std()),
        "rms": float(np.sqrt(np.mean(a * a))), "min": float(a.min()),
        "max": float(a.max()), "p95_abs": float(np.percentile(abs(a), 95)),
    }


def quaternion(fields: dict, key: str | None = None) -> np.ndarray:
    q = np.array(fields[key] if key else [fields[f"q{i}"] for i in range(1, 5)], dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or abs(norm - 1) > 0.02:
        raise ValueError("Invalid attitude quaternion")
    return q / norm


def rotation(q: np.ndarray) -> Rotation:
    return Rotation.from_quat(q[..., [1, 2, 3, 0]])


def initial_attitude(rows: list[dict]) -> dict | None:
    if not rows:
        return None
    t0 = rows[0]["time"]
    selected = [row for row in rows if row["time"] <= t0 + 2]
    q = rotation(np.array([row["q"] for row in selected])).mean()
    matrix = q.as_matrix()
    z = matrix[:, 2]
    forward = matrix[:, 0]
    spread = (q.inv() * rotation(np.array([row["q"] for row in selected]))).magnitude()
    # Derive angles from the matrix without an Euler decomposition at gimbal lock.
    roll = math.degrees(math.atan2(matrix[2, 1], matrix[2, 2]))
    pitch = math.degrees(math.asin(float(np.clip(-matrix[2, 0], -1, 1))))
    heading = math.degrees(math.atan2(forward[1], forward[0])) % 360
    return {
        "start_s": t0, "samples": len(selected), "roll_deg": roll,
        "pitch_deg": pitch, "heading_deg": heading,
        "body_z_ned": z.tolist(), "forward_ned": forward.tolist(),
        "body_z_tilt_from_down_deg": math.degrees(math.acos(float(np.clip(z[2], -1, 1)))),
        "spread_p95_deg": float(np.percentile(np.degrees(spread), 95)),
        "q_wxyz": q.as_quat()[[3, 0, 1, 2]].tolist(),
        "group": "body X points up" if forward[2] < -0.5 else
                 "body X points down" if forward[2] > 0.5 else "body X near horizontal",
    }


def mismatch(actual: np.ndarray, desired: np.ndarray) -> tuple[float, float, float]:
    ra, rd = rotation(actual), rotation(desired)
    relative = ra.inv() * rd
    full = math.degrees(float(relative.magnitude()))
    tilt = math.degrees(math.acos(float(np.clip(np.dot(ra.as_matrix()[:, 2], rd.as_matrix()[:, 2]), -1, 1))))
    x, y, z, w = relative.as_quat()
    # Swing-twist decomposition about actual body Z, not singular Euler yaw.
    twist = (math.degrees(2 * math.atan2(z, w)) + 180) % 360 - 180
    if math.hypot(w, z) < 1e-8:
        raise ValueError("Undefined body-Z twist at 180-degree swing")
    return full, tilt, twist


def classify(rms: float) -> str:
    return "smooth" if rms < 5 else "moderate" if rms < 15 else "rough"


def spectral_metrics(times: np.ndarray, values: np.ndarray) -> dict | None:
    if len(times) < 20:
        return None
    times, unique = np.unique(times, return_index=True)
    values = values[unique]
    dt = float(np.median(np.diff(times)))
    if dt <= 0 or dt > 0.025:
        return None
    spectra = []
    for indices in np.split(np.arange(len(times)), np.flatnonzero(np.diff(times) > 0.03) + 1):
        if len(indices) < 2:
            continue
        t = times[indices]
        grid = np.arange(t[0], t[-1], 0.01)
        if len(grid) < 200:
            continue
        y = np.interp(grid, t, values[indices])
        f, power = signal.welch(y, fs=100, nperseg=200, noverlap=100, detrend="linear")
        spectra.append((f, power, len(grid)))
    if not spectra:
        return None
    f = spectra[0][0]
    power = np.average([part[1] for part in spectra], axis=0, weights=[part[2] for part in spectra])
    band = (f >= 3) & (f <= 15)
    k = np.flatnonzero(band)[np.argmax(power[band])]
    # Bin-sum integration includes the 3/15 Hz endpoints; identical across runs.
    return {
        "peak_hz_3_15": float(f[k]),
        "band_3_15_rms_deg_s": float(np.sqrt(np.sum(power[band]) * (f[1] - f[0]))),
        "clean_seconds": sum(part[2] for part in spectra) / 100,
        "segments": len(spectra),
    }


def dataframe(path: Path, clock: VehicleClock, epoch: int, active: list[tuple[float, float]]) -> dict:
    reader = DFReader.DFReader_binary(str(path))
    counts: Counter[str] = Counter()
    selected: dict[str, list[dict]] = defaultdict(list)
    pars = {}
    errors = []
    while (message := reader.recv_msg()) is not None:
        name = message.get_type()
        counts[name] += 1
        if name == "PARM" and message.Name in PARAMETERS:
            pars[message.Name] = message.Value
        if name == "BAD_DATA":
            errors.append(str(message))
        if name not in ("PIDY", "RATE", "RCOU", "IMU", "ESC", "DSF", "SWSH", "VIBE"):
            continue
        mapped = clock.session_time(epoch, message.TimeUS / 1e6)
        if mapped is None:
            raise ValueError("No matching vehicle epoch for DataFlash log")
        row = message.to_dict()
        row["session_s"] = mapped
        selected[name].append(row)
    result = {
        "file": path.name, "counts": dict(counts), "parameters": pars,
        "bad_data": errors, "streams": {}, "active": {},
    }
    for name, rows in selected.items():
        instances = defaultdict(list)
        for row in rows:
            instance_field = {"IMU": "I", "ESC": "Instance", "VIBE": "IMU"}.get(name)
            instance = row[instance_field] if instance_field else 0
            instances[instance].append(row)
        result["streams"][name] = {}
        for instance, group in instances.items():
            ts = np.array([row["session_s"] for row in group])
            delta = np.diff(ts)
            positive = delta[delta > 0]
            result["streams"][name][str(instance)] = {
                "samples": len(group), "first_s": float(ts[0]), "last_s": float(ts[-1]),
                "median_hz": float(1 / np.median(positive)) if len(positive) else None,
                "max_gap_s": float(delta.max()) if len(delta) else None,
            }
    for name, key, scale in (("PIDY", "Err", 180 / math.pi), ("RATE", "Y", 1), ("RCOU", "C9", 1)):
        rows = [row for row in selected[name] if any(lo <= row["session_s"] < hi for lo, hi in active)]
        result["active"][name] = stats([row[key] * scale for row in rows])
    result["logger_dropped_max"] = max((row["Dp"] for row in selected["DSF"]), default=None)
    result["imu_active"] = {}
    for instance in sorted({row["I"] for row in selected["IMU"]}):
        rows = [row for row in selected["IMU"] if row["I"] == instance and any(lo <= row["session_s"] < hi for lo, hi in active)]
        result["imu_active"][str(instance)] = {
            "gyro_z_deg_s": stats([math.degrees(row["GyrZ"]) for row in rows]),
        }
    result["raw_imu_batches"] = counts["ISBH"] + counts["ISBD"]
    return result


def inspect(folder: Path) -> dict:
    path = folder / "mavlog.json"
    result: dict = {"experiment": folder.name, "folder": str(folder), "export": path.exists()}
    if not path.exists():
        result["classification"] = "no export"
        result["files"] = [{"name": p.name, "bytes": p.stat().st_size} for p in folder.iterdir() if p.is_file()]
        notes = folder / "experiment.txt"
        if notes.exists():
            for line in notes.read_text(encoding="utf-8").splitlines():
                if line.startswith("LinkHub run ID: "):
                    run_id = line.removeprefix("LinkHub run ID: ").strip()
                    journal = EXPERIMENTS.parent / run_id
                    result["run_id"] = run_id
                    result["journal"] = str(journal)
                    result["journal_exists"] = journal.is_dir()
                    if journal.is_dir():
                        query = subprocess.run(
                            [str(_linkhub_binary()), "query", str(journal), "types"],
                            check=True, capture_output=True, text=True,
                        )
                        result["journal_types_summary"] = query.stdout.strip()
        return result
    with path.open(encoding="utf-8") as file:
        header = file.readline().split(',"records":[', 1)[0]
    metadata = json.loads(header + "}")["experiment"]
    journal = EXPERIMENTS.parent / metadata["run_id"]
    result["journal"] = str(journal)
    result["journal_exists"] = journal.is_dir()
    if not result["journal_exists"]:
        raise FileNotFoundError(f"Canonical journal missing: {journal}")
    subprocess.run([
        str(_linkhub_binary()), "query", str(journal),
        "--after", str(cursor_sequence(metadata["start_cursor"]) - 1),
        "--through", str(cursor_sequence(metadata["end_cursor"])), "types",
    ], check=True, capture_output=True, text=True)
    baseline = analyze_session(path)
    result["checker"] = {
        "signals": baseline["signals"], "quality": baseline["quality"],
        "tracking": baseline["tracking"], "windows": baseline["windows"],
        "marks": baseline["marks"], "motor_events": baseline["motor_events"],
        "warnings": baseline["warnings"],
    }
    with path.open(encoding="utf-8") as file:
        export = json.load(file)
    records = export["records"]
    if export["record_count"] != len(records):
        raise ValueError("Export record count mismatch")
    origin = metadata["started_at_ns"]
    result["duration_s"] = (metadata["stopped_at_ns"] - origin) / 1e9
    result["run_id"] = metadata["run_id"]
    identity = baseline["vehicle"]
    if identity is None:
        result["classification"] = "no vehicle heartbeat"
        return result
    received = [
        record for record in records if record["kind"] == "mavlink.rx"
        and record["data"]["system_id"] == identity["system_id"]
        and record["data"]["component_id"] == identity["component_id"]
    ]
    clock = VehicleClock([
        (record["sim_clock"]["epoch"], (record["ingest_time_ns"] - origin) / 1e9, stamp)
        for record in received
        if (stamp := vehicle_time_s(record["data"]["message_name"], record["data"]["fields"])) is not None
    ])
    epochs = {record["sim_clock"]["epoch"] for record in received}
    if len(epochs) != 1 and list(folder.glob("*.BIN")):
        raise ValueError("Cannot unambiguously align a DataFlash log across multiple epochs")
    rows: dict[str, list[dict]] = defaultdict(list)
    state = None
    state_time = -math.inf
    block = 0
    for record in received:
        name, fields = record["data"]["message_name"], record["data"]["fields"]
        time = (record["ingest_time_ns"] - origin) / 1e9
        if name == "HEARTBEAT":
            new = ("MAV_MODE_FLAG_SAFETY_ARMED" in fields["base_mode"].split(" | "), fields["custom_mode"], record["sim_clock"]["epoch"])
            if new != state or time - state_time > 3:
                block += 1
            state, state_time = new, time
        if name not in ("ATTITUDE_QUATERNION", "ATTITUDE_TARGET", "SERVO_OUTPUT_RAW", "RPM", "DEBUG_FLOAT_ARRAY", "PID_TUNING"):
            continue
        stamp = vehicle_time_s(name, fields)
        if name == "ATTITUDE_TARGET":
            stamp = fields["time_boot_ms"] / 1000
        epoch = record["sim_clock"]["epoch"]
        mapped = clock.session_time(epoch, stamp) if stamp is not None else time
        if mapped is None:
            raise ValueError("Unmapped vehicle clock")
        row = {"time": mapped, "epoch": epoch, "fields": fields, "block": block,
               "enabled": state is not None and state[0] and time - state_time <= 3,
               "mode": state[1] if state else None}
        if name == "ATTITUDE_QUATERNION":
            row["q"] = quaternion(fields).tolist()
        elif name == "ATTITUDE_TARGET":
            row["q"] = quaternion(fields, "q").tolist()
        rows[name].append(row)
    for group in rows.values():
        group.sort(key=lambda row: (row["epoch"], row["time"]))
    result["initial"] = initial_attitude(rows["ATTITUDE_QUATERNION"])
    result["initial_target"] = initial_attitude(rows["ATTITUDE_TARGET"])
    result["first_guided"] = initial_attitude([row for row in rows["ATTITUDE_QUATERNION"] if row["enabled"] and row["mode"] == 20])
    snapshot_path = folder / "snapshot.json"
    result["snapshot"] = json.loads(snapshot_path.read_text(encoding="utf-8")) if snapshot_path.exists() else None
    params_path = folder / "parameters.json"
    params = {}
    if params_path.exists():
        params = {entry["name"]: entry["value"] for entry in json.loads(params_path.read_text(encoding="utf-8"))["parameters"]}
    result["parameters"] = {key: params[key] for key in PARAMETERS if key in params}
    result["parameter_count"] = len(params)
    result["files"] = [{"name": p.name, "bytes": p.stat().st_size} for p in folder.iterdir() if p.is_file()]
    onboard_path = folder / "onboard_logs.json"
    onboard = json.loads(onboard_path.read_text(encoding="utf-8")) if onboard_path.exists() else None
    result["onboard_manifest"] = {key: value for key, value in onboard.items() if key != "at_start"} if onboard else None
    result["capture_counts"] = {
        "csv": sum(record["kind"] == "diagnostic.event" and record["data"].get("event") == "csv.sample" for record in records),
        "video_events": sum(record["kind"] == "diagnostic.event" and "video" in record["data"].get("event", "") for record in records),
    }
    changes = []
    for record in records:
        if record["kind"] == "mavlink.tx" and record["data"]["message_name"] == "PARAM_SET":
            fields = record["data"]["fields"]
            changes.append({"time": (record["ingest_time_ns"] - origin) / 1e9,
                            "name": fields.get("param_id"), "value": fields.get("param_value")})
    result["parameter_changes"] = changes
    # Gate on rotor operation, not instantaneous PWM: clipping is part of the waveform.
    servo = rows["SERVO_OUTPUT_RAW"]
    rpm = rows["RPM"]
    st = np.array([row["time"] for row in servo])
    rt = np.array([row["time"] for row in rpm])
    def active_at(time: float, epoch: int) -> bool:
        si, ri = np.searchsorted(st, time, side="right") - 1, np.searchsorted(rt, time, side="right") - 1
        if si < 0 or ri < 0:
            return False
        s, r = servo[si], rpm[ri]
        return bool(
            s["epoch"] == r["epoch"] == epoch and s["enabled"] and s["mode"] == 20
            and time - s["time"] <= 0.2 and time - r["time"] <= 0.5
            and s["fields"].get("port") == 0
            and r["fields"].get("rpm1", 0) > 100
        )
    targets = rows["ATTITUDE_TARGET"]
    tt = np.array([row["time"] for row in targets])
    analysis_rows = []
    for row in rows["ATTITUDE_QUATERNION"]:
        time = row["time"]
        if not active_at(time, row["epoch"]):
            continue
        target_index = np.searchsorted(tt, time)
        candidates = [i for i in [target_index - 1, target_index] if 0 <= i < len(targets)]
        target = min((targets[i] for i in candidates), key=lambda other: abs(other["time"] - time), default=None)
        error = None
        if target is not None and target["epoch"] == row["epoch"] and abs(target["time"] - time) <= 0.03:
            error = mismatch(np.array(row["q"]), np.array(target["q"]))
        fields = row["fields"]
        analysis_rows.append({
            "time": time, "block": row["block"], "q": row["q"],
            "gyro": math.degrees(fields["yawspeed"]),
            "roll_rate": math.degrees(fields["rollspeed"]),
            "pitch_rate": math.degrees(fields["pitchspeed"]),
            "mismatch": error,
            "thrust": target["fields"]["thrust"] if error is not None and target is not None else None,
        })
    windows = []
    grouped = defaultdict(list)
    for row in analysis_rows:
        grouped[row["block"], math.floor(row["time"] / 10)].append(row)
    intervals = []
    for (block_id, index), group in sorted(grouped.items()):
        t = np.array([row["time"] for row in group])
        if len(t) < 2:
            continue
        gaps = np.diff(t)
        coverage = float(np.minimum(gaps, 0.03).sum() / 10)
        span = float(t[-1] - t[0])
        # Five observed seconds per fixed ten-second bin, not merely two endpoints.
        if coverage < 0.5 or span < 5:
            continue
        actuator = [
            row["fields"]["servo9_raw"] for row in servo if row["block"] == block_id
            and t[0] <= row["time"] <= t[-1] and row["fields"].get("port") == 0
        ]
        if not actuator or max(actuator) <= 1000:
            continue
        gyro = np.array([row["gyro"] for row in group])
        mismatches = [row["mismatch"] for row in group if row["mismatch"] is not None]
        local_pid = [
            row for row in rows["PID_TUNING"] if row["block"] == block_id
            and t[0] <= row["time"] <= t[-1]
            and row["fields"].get("axis", {}).get("type") == "PID_TUNING_YAW"
        ]
        item = {
            "start_s": index * 10, "block": block_id, "samples": len(group),
            "coverage": coverage, "max_gap_s": float(gaps.max()),
            "gyro": stats(gyro), "class": classify(float(np.sqrt(np.mean(gyro**2)))),
            "servo9": stats(actuator),
            "servo9_off_fraction": sum(value <= 1000 for value in actuator) / len(actuator),
            "spectrum": spectral_metrics(t, gyro), "orientation": initial_attitude(group),
            "mismatch_full_deg": stats([error[0] for error in mismatches]),
            "mismatch_tilt_deg": stats([error[1] for error in mismatches]),
            "mismatch_twist_deg": stats([error[2] for error in mismatches]),
            "thrust": stats([row["thrust"] for row in group if row["thrust"] is not None]),
            "pid_desired_deg_s": stats([math.degrees(row["fields"]["desired"]) for row in local_pid]),
        }
        windows.append(item)
        intervals.append((float(t[0]), float(t[-1])))
    result["windows"] = windows
    if windows:
        categories = Counter(window["class"] for window in windows)
        result["window_classes"] = dict(categories)
        result["classification"] = next(iter(categories)) if len(categories) == 1 else "mixed"
        result["median_window_rms"] = float(np.median([window["gyro"]["rms"] for window in windows]))
        result["max_window_rms"] = max(window["gyro"]["rms"] for window in windows)
        result["first_active"] = initial_attitude(analysis_rows)
    else:
        result["classification"] = "insufficient active coverage"
    result["dataflash"] = [dataframe(path, clock, next(iter(epochs)), intervals) for path in sorted(folder.glob("*.BIN"))]
    for capture in result["dataflash"]:
        if capture["bad_data"]:
            raise ValueError(f"{folder.name}: DataFlash decode errors")
    return result


def correlations(experiments: list[dict]) -> dict:
    usable = [row for row in experiments if row.get("windows") and row.get("initial")]
    output: dict = {"experiments": len(usable), "all_windows": sum(len(row["windows"]) for row in usable)}
    for axis, key in [("initial_pitch", "pitch_deg"), ("initial_body_z_tilt", "body_z_tilt_from_down_deg")]:
        x = [row["initial"][key] for row in usable]
        y = [row["median_window_rms"] for row in usable]
        output[axis + "_vs_median_rms_r"] = float(np.corrcoef(x, y)[0, 1]) if len(x) >= 3 and np.std(x) > 0 else None
    output["initial_orientation_groups"] = {
        group: {
            "experiments": len(members),
            "median_experiment_rms_deg_s": float(np.median([row["median_window_rms"] for row in members])),
            "members": [row["experiment"] for row in members],
        }
        for group in sorted({row["initial"]["group"] for row in usable})
        if (members := [row for row in usable if row["initial"]["group"] == group])
    }
    pairs = []
    for index, left in enumerate(usable):
        for right in usable[index + 1:]:
            a, b = left["initial"], right["initial"]
            angle = math.degrees(float((rotation(np.array(a["q_wxyz"])).inv() *
                                        rotation(np.array(b["q_wxyz"]))).magnitude()))
            axis_angle = math.degrees(math.acos(float(np.clip(np.dot(a["body_z_ned"], b["body_z_ned"]), -1, 1))))
            if angle <= 15:
                pairs.append({
                    "experiments": [left["experiment"], right["experiment"]],
                    "initial_full_attitude_difference_deg": angle,
                    "initial_rotor_axis_difference_deg": axis_angle,
                    "median_yaw_rms_deg_s": [left["median_window_rms"], right["median_window_rms"]],
                })
    output["similar_initial_attitudes_within_15_deg"] = pairs
    windows = [window for row in usable for window in row["windows"]]
    mismatch_windows = [window for window in windows if window["mismatch_full_deg"]["n"]]
    output["window_level_associations_not_independent"] = {}
    for key in ["mismatch_full_deg", "mismatch_tilt_deg", "mismatch_twist_deg"]:
        x = [window[key]["rms"] for window in mismatch_windows]
        y = [window["gyro"]["std"] for window in mismatch_windows]
        output["window_level_associations_not_independent"][key + "_vs_yaw_std_r"] = (
            float(np.corrcoef(x, y)[0, 1]) if len(x) >= 3 and np.std(x) > 0 else None
        )
    centered = []
    for row in usable:
        group = [window for window in row["windows"] if window["mismatch_twist_deg"]["n"]]
        if len(group) < 3:
            continue
        values = np.array([[window["mismatch_twist_deg"]["rms"], window["gyro"]["std"]] for window in group])
        centered.extend(values - values.mean(axis=0))
    a = np.array(centered)
    output["within_experiment_centered_twist_vs_yaw_std_r"] = (
        float(np.corrcoef(a.T)[0, 1]) if len(a) >= 3 and np.all(a.std(axis=0) > 0) else None
    )
    return output


def render(experiments: list[dict], associations: dict) -> str:
    def number(value: float | None) -> str:
        return "-" if value is None else f"{value:.1f}"
    def cell(value: object) -> str:
        return f"<td>{html.escape(str(value))}</td>"
    interpretation = "<h2>Orientation-mismatch hypothesis</h2><ul>"
    for group, values in associations["initial_orientation_groups"].items():
        interpretation += (
            f"<li>{html.escape(group)}: {values['experiments']} experiments; "
            f"median experiment yaw RMS {values['median_experiment_rms_deg_s']:.1f} deg/s.</li>"
        )
    interpretation += (
        "<li>Yaw-axis twist error and yaw-rate variation are associated: pooled "
        f"r = {associations['window_level_associations_not_independent']['mismatch_twist_deg_vs_yaw_std_r']:.2f}; "
        "after centering within each experiment, "
        f"r = {associations['within_experiment_centered_twist_vs_yaw_std_r']:.2f}.</li>"
        "<li>This does not identify a cause: an oscillating vehicle itself creates "
        "attitude error, and target and gyro are signals in the same feedback loop. "
        "A wrong anchor, loop instability, load, and actuator clipping are not isolated.</li>"
        "<li>Initial pose is not sufficient to predict the result. See the nearly "
        "identical-pose comparisons below; the board can also move substantially "
        "between experiment start and motor operation.</li></ul>"
    )
    rows = []
    for row in experiments:
        initial = row.get("initial", {})
        flash = row.get("dataflash", [])
        availability = (
            "journal + export" if row.get("journal_exists") and row["export"] else
            "journal; no export" if row.get("journal_exists") else "journal not resolved; no export"
        )
        if row.get("parameter_count"):
            availability += f"; {row['parameter_count']} params + scripts"
        if flash:
            availability += "; BIN"
        elif (row.get("onboard_manifest") or {}).get("state") == "failed":
            availability += "; BIN download failed"
        capture_counts = row.get("capture_counts", {})
        if capture_counts.get("csv"):
            availability += f"; {capture_counts['csv']} exported CSV rows"
        videos = [
            item for item in row.get("files", [])
            if Path(item["name"]).suffix.lower() in (".webm", ".mp4")
        ]
        if videos:
            availability += f"; {len(videos)} video files"
        rows.append("<tr>" + "".join(cell(value) for value in [
            row["experiment"], row["classification"],
            number(row.get("median_window_rms")), number(row.get("max_window_rms")),
            str(row.get("window_classes", {})),
            initial.get("group", "-"),
            f"{number(initial.get('roll_deg'))}, {number(initial.get('pitch_deg'))}, {number(initial.get('heading_deg'))}",
            ", ".join(f"{value:.3f}" for value in initial.get("body_z_ned", [])),
            availability,
        ]) + "</tr>")
    details = []
    flash_rows = []
    for row in experiments:
        for capture in row.get("dataflash", []):
            streams = capture["streams"]
            flash_rows.append("<tr>" + "".join(cell(value) for value in [
                row["experiment"], capture["file"],
                number(streams["PIDY"]["0"]["median_hz"]),
                number(streams["RCOU"]["0"]["median_hz"]),
                ", ".join(f"{key}: {value['median_hz']:.1f}" for key, value in streams.get("IMU", {}).items()),
                ", ".join(f"{key}: {value['median_hz']:.1f}" for key, value in streams.get("ESC", {}).items()),
                capture["logger_dropped_max"], capture["raw_imu_batches"],
            ]) + "</tr>")
        if not row.get("windows"):
            continue
        parts = []
        for window in row["windows"]:
            spectrum = window["spectrum"] or {}
            parts.append("<tr>" + "".join(cell(value) for value in [
                f"{window['start_s']}..{window['start_s']+10}",
                window["class"], number(window["gyro"]["rms"]),
                f"{window['coverage']*100:.0f}%", number(spectrum.get("peak_hz_3_15")),
                number(window["gyro"]["std"]),
                number(window["mismatch_full_deg"].get("mean")),
                number(window["mismatch_tilt_deg"].get("mean")),
                number(window["mismatch_twist_deg"].get("rms")),
                number(window["pid_desired_deg_s"].get("rms")),
                f"{window['servo9_off_fraction']*100:.0f}%",
            ]) + "</tr>")
        details.append(f"<details><summary>{html.escape(row['experiment'])}</summary>"
                       "<table><tr><th>Seconds</th><th>Class</th><th>Yaw RMS deg/s</th>"
                       "<th>Coverage</th><th>3–15 Hz peak</th><th>Yaw std °/s</th><th>Full attitude error °</th>"
                       "<th>Rotor-axis error °</th><th>Body-Z twist RMS °</th><th>Desired yaw-rate RMS</th>"
                       "<th>Motor output at off/low rail</th></tr>"
                       + "".join(parts) + "</table></details>")
    return """<!doctype html><meta charset="utf-8"><title>Yaw experiment classification</title>
<style>body{background:#121920;color:#e5edf5;font:14px system-ui;margin:28px}
table{border-collapse:collapse;width:100%;margin:16px 0}td,th{padding:8px;border:1px solid #394957;text-align:left}
th{background:#243441}tr:hover{background:#1b2b38}details{margin:14px 0}p{max-width:1100px;line-height:1.55}</style>
<h1>Yaw smoothness, initial orientation, and captured evidence</h1>""" + interpretation + """
<p>Descriptive classes, not flight-acceptance limits: smooth &lt;5 deg/s yaw-rate RMS;
moderate 5–15; rough ≥15. Runs containing multiple window classes are mixed.
Only armed GUIDED_NOGPS windows with rotor RPM &gt;100 and at least one servo 9
output above its confirmed 1000 µs off value are used. Instantaneous PWM does not
gate gyro samples: motor-off/clipped portions of an active waveform are retained.
Each fixed 10-second window needs ≥5 seconds of vehicle-clock coverage. Raw body-Z gyro
RMS is used, not differentiation of Euler yaw. Data gaps are not bridged for spectra.</p>
<p>Window classifications include spin-up, collective changes, and shutdown transients;
mixed does not mean every steady operating point oscillates. The detailed table
also shows yaw-rate standard deviation to distinguish variation from a sustained turn.</p>
<p>Initial attitude is the mean of the first two available seconds of each experiment,
not power-on attitude. R/P/H means roll, pitch, heading in degrees. Body Z is a unit
vector in NED. Full quaternion and rotor-axis errors avoid Euler singularities.
The motor rig may intentionally constrain an attitude target; a nonzero error alone
is not proof of an unstable controller.</p>
<p>Desired attitude means ArduPilot's internally shaped attitude target reported by
ATTITUDE_TARGET, not a direct log of Lua's original captured anchor quaternion.
These captures therefore cannot establish an exact raw-anchor mismatch. Orientation
groups describe body X pointing up/down (NED vertical component below -0.5/above 0.5)
or near horizontal; they are descriptive bins, not distinct hardware configurations.</p>
<p>BIN logs are checked for per-stream rates and overlap. Onboard PIDY/RATE/RCOU here
are only about 10 Hz: they cannot resolve the previously observed ~8.6 Hz oscillation.
IMU logs are not raw high-rate batches; no ISBH/ISBD capture is present. Use the faster
vehicle-timed MAVLink gyro for that frequency analysis. PID_TUNING is receive-timed and
used only for aggregate desired-rate statistics.</p>
<p>ESC records are logged at about 100 Hz, which is useful additional evidence, but
record rate is not proof of equally fast fresh RPM measurements. CSV row counts below
are those in the exported receipt-time window; late-arriving batches can contain
additional acquisition-time samples. Video availability means files are present,
not independent verification of their contents.</p>
<table><tr><th>Experiment (UTC)</th><th>Class</th><th>Median window RMS °/s</th>
<th>Worst window RMS °/s</th><th>Window counts</th><th>Initial orientation group</th><th>Initial R/P/H °</th>
<th>Initial body Z [N,E,D]</th><th>Available evidence</th></tr>""" + "".join(rows) + """
</table><h2>Onboard DataFlash capture quality</h2>
<table><tr><th>Experiment</th><th>BIN</th><th>PIDY Hz</th><th>RCOU Hz</th>
<th>IMU instance: Hz</th><th>ESC instance: Hz</th><th>Max dropped blocks</th>
<th>Raw batch records</th></tr>""" + "".join(flash_rows) + """
</table><h2>Associations (descriptive; not causal)</h2><pre>""" + html.escape(json.dumps(associations, indent=2)) + """
</pre><p>Orientation, date, control gains, collective, rotor speed, and physical rig setup
are not independently randomized. Windows within one experiment are not independent
replicates. A heading correlation must use circular statistics, not a linear degree value.</p>
<h2>Window evidence</h2>""" + "".join(details)


def main() -> None:
    OUTPUT.mkdir(parents=True, exist_ok=True)
    experiments = []
    for folder in sorted(EXPERIMENTS.iterdir()):
        if not folder.is_dir():
            continue
        print(f"Inspecting {folder.name}", flush=True)
        result = inspect(folder)
        experiments.append(result)
        print(json.dumps({key: result.get(key) for key in ["experiment", "classification", "median_window_rms", "window_classes"]}), flush=True)
        (OUTPUT / "experiments.json").write_text(json.dumps(experiments, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    associations = correlations(experiments)
    (OUTPUT / "classification.html").write_text(render(experiments, associations), encoding="utf-8")
    print(json.dumps(associations, indent=2), flush=True)


if __name__ == "__main__":
    main()
