"""Read-only inventory of the six December camera experiments.

Run with ``uv run --no-sync --with opencv-python-headless python
-m analysis.rotor_blades.experiment_inventory``. All generated files go below
videoanalysis\\inventory; original exports are never rewritten.
"""

import argparse
import csv
import hashlib
import json
import re
import subprocess
from collections import Counter, defaultdict
from collections.abc import Iterator, Sequence
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import ArrayLike


EXCLUDED = "20261125T162618Z_smoothing-running_51b04718"
RATIO = 10.88


def dump(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")


def summary(values: ArrayLike) -> dict[str, int | float]:
    a = np.asarray(values, dtype=float)
    if not len(a):
        return {"count": 0}
    return {
        "count": len(a), "min": float(a.min()), "max": float(a.max()),
        "median": float(np.median(a)),
        "p05": float(np.quantile(a, .05)), "p95": float(np.quantile(a, .95)),
    }


def records(path: Path) -> Iterator[tuple[str, dict[str, Any]]]:
    """Validate the saved line-oriented export and its authoritative trailer."""
    with path.open(encoding="utf-8") as source:
        first = source.readline()
        if not first.rstrip().endswith('"records":['):
            raise ValueError(f"Unexpected export framing: {path}")
        header = json.loads(first.rstrip()[:-1] + "[]}")
        yield "header", header
        for count, line in enumerate(source):
            if line.startswith("],"):
                trailer = json.loads("{" + line.strip()[2:])
                if trailer["record_count"] != count:
                    raise ValueError(f"{path}: trailer {trailer} != {count}")
                if source.read().strip():
                    raise ValueError(f"Data after trailer: {path}")
                yield "trailer", trailer
                return
            yield "record", json.loads(line.rstrip().removesuffix(","))
        raise ValueError(f"Missing trailer: {path}")


def schema(path: Path) -> dict[str, Any] | None:
    if not path.exists():
        return None
    text = path.read_text(encoding="utf-8")
    block = re.search(r"local _diag_nvf_keys = \{(.*?)\n\}", text, re.S)
    if block is None:
        raise ValueError(f"No captured schema in {path}")
    clean = re.sub(r"--[^\n]*", "", block[1])
    keys = re.findall(r'"([^"]+)"', clean)
    return {
        "path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "keys": keys, "validity": "data[0] bit (i-1) validates data[i]; Lua keys are 1-based",
        "OL_COL_index": keys.index("OL_COL") + 1,
        "OL_COL_bit": 1 << keys.index("OL_COL"),
        "semantics": "OL_COL is controller requested thrust fraction, not measured blade pitch or servo feedback. Captured emitter never clears _diag_nvf: mask validity means set at least once since script start, NOT fresh this tick. May remain stale when inactive/disarmed.",
    }


def telemetry(folder: Path, out: Path, captured: dict[str, Any] | None) -> dict[str, Any]:
    path = folder / "mavlog.json"
    if not path.exists():
        return {"available": False, "reason": "No saved mavlog.json"}
    stats = defaultdict(list)
    bins = defaultdict(lambda: defaultdict(list))
    sources = Counter()
    message_counts = Counter()
    last = {}
    events = []
    clock_offsets = defaultdict(list)
    changes = []
    plateaus = []
    active_plateau = None
    yaw_last = -float("inf")
    header: dict[str, Any] | None = None
    trailer: dict[str, Any] | None = None
    start: int | None = None
    n = 0
    series_path = out / "telemetry.csv"
    columns = [
        "receipt_epoch_ns", "experiment_receipt_elapsed_s", "source",
        "vehicle_time_boot_milliseconds", "vehicle_time_microseconds",
        "journal_vehicle_boot_milliseconds", "journal_vehicle_clock_quality", "journal_vehicle_clock_epoch",
        "motor_rpm", "rotor_rpm_assuming_10_88", "controller_OL_COL_latched",
        "commanded_RAWES_COL", "commanded_RAWES_THR", "yaw_rate_rad_s",
        "diag_mask", "raw_diag_data13_unverified", "schema_verified", "armed", "vehicle_custom_mode",
    ]
    with series_path.open("w", newline="", encoding="utf-8") as target:
        writer = csv.DictWriter(target, fieldnames=columns)
        writer.writeheader()
        for kind, record in records(path):
            if kind == "header":
                header = dict(record["experiment"])
                start = header["started_at_ns"]
                continue
            if kind == "trailer":
                trailer = record
                continue
            if start is None:
                raise ValueError(f"Record before experiment header: {path}")
            n += 1
            data = record.get("data", {})
            receipt = record["ingest_time_ns"]
            elapsed = (receipt - start) / 1e9
            if record["kind"] == "diagnostic.event":
                text = json.dumps(data)
                if data.get("event") != "csv.sample" and any(word in text.lower() for word in ("video", "camera", "recording", "clock", "experiment.")):
                    events.append({"receipt_epoch_ns": receipt, "elapsed_s": elapsed, "data": data})
                continue
            if not record["kind"].startswith("mavlink."):
                continue
            direction = data.get("direction")
            source = (direction, data.get("system_id"), data.get("component_id"))
            sources[str(source)] += 1
            name, f = data.get("message_name"), data.get("fields", {})
            vehicle = source == ("rx", 1, 1)
            if not vehicle and direction != "tx":
                continue
            message_counts[f"{direction}:{name}"] += 1
            row = {
                "receipt_epoch_ns": receipt, "experiment_receipt_elapsed_s": elapsed,
                "source": f"{direction}:sys{source[1]}:comp{source[2]}:{name}",
                "vehicle_time_boot_milliseconds": f.get("time_boot_ms", "") if vehicle else "",
                "vehicle_time_microseconds": f.get("time_usec", "") if vehicle else "",
                "journal_vehicle_boot_milliseconds": record.get("sim_clock", {}).get("time_boot_ms", ""),
                "journal_vehicle_clock_quality": record.get("sim_clock", {}).get("quality", ""),
                "journal_vehicle_clock_epoch": record.get("sim_clock", {}).get("epoch", ""),
            }
            if vehicle:
                boot = f.get("time_boot_ms")
                if boot is None and name == "DEBUG_FLOAT_ARRAY":
                    boot = f.get("time_usec", 0) / 1000
                if boot is not None:
                    clock_offsets[name].append(receipt / 1e9 - boot / 1000)
            keep = False
            if vehicle and name == "RPM":
                v = float(f["rpm1"])
                row.update(motor_rpm=v, rotor_rpm_assuming_10_88=v / RATIO)
                stats["motor_rpm"].append(v)
                bins[int(elapsed)]["rpm"].append(v)
                keep = True
            elif vehicle and name == "DEBUG_FLOAT_ARRAY" and f.get("name", "").rstrip("\0") == "RAWES_DIAG":
                a = f["data"]
                mask = int(a[0])
                row.update(diag_mask=mask, schema_verified=bool(captured))
                stats["diag_mask"].append(mask)
                if captured:
                    i = captured["OL_COL_index"]
                    if mask & captured["OL_COL_bit"]:
                        v = float(a[i])
                        row["controller_OL_COL_latched"] = v
                        stats["controller_OL_COL_latched"].append(v)
                        bins[int(elapsed)]["collective"].append(v)
                        if active_plateau is not None and abs(v - active_plateau["collective"]) < 1e-5 and elapsed - active_plateau["end_receipt_elapsed_s"] < .3:
                            active_plateau["end_receipt_elapsed_s"] = elapsed
                            active_plateau["samples"] += 1
                        else:
                            active_plateau = {"start_receipt_elapsed_s": elapsed, "end_receipt_elapsed_s": elapsed, "collective": v, "samples": 1}
                            plateaus.append(active_plateau)
                    gz_i = captured["keys"].index("YFF_GZ") + 1
                    if mask & (1 << (gz_i - 1)):
                        row["yaw_rate_rad_s"] = a[gz_i]
                elif len(a) > 13:
                    row["raw_diag_data13_unverified"] = a[13]
                keep = True
            elif vehicle and name == "HEARTBEAT":
                base_mode = f["base_mode"]
                row["armed"] = "MAV_MODE_FLAG_SAFETY_ARMED" in base_mode if isinstance(base_mode, str) else bool(int(base_mode) & 128)
                row["vehicle_custom_mode"] = f.get("custom_mode", "")
                keep = True
            elif vehicle and name in ("ATTITUDE", "ATTITUDE_QUATERNION") and elapsed - yaw_last >= .1:
                yaw_last = elapsed
                row["yaw_rate_rad_s"] = f["yawspeed"]
                stats["yaw_rate_rad_s"].append(f["yawspeed"])
                keep = True
            if name in ("NAMED_VALUE_FLOAT", "NAMED_VALUE_INT", "PARAM_SET", "PARAM_VALUE"):
                field = "param_id" if name.startswith("PARAM") else "name"
                key = str(f.get(field, "")).rstrip("\0")
                value = f.get("param_value") if name.startswith("PARAM") else f.get("value")
                if key.startswith(("RAWES", "H_COL", "H_CYC")):
                    identity = (direction, name, key)
                    if identity not in last or last[identity] != value:
                        last[identity] = value
                        changes.append({
                            "receipt_epoch_ns": receipt, "elapsed_s": elapsed,
                            "source": row["source"], "name": key, "value": value,
                            "sender_time_boot_milliseconds": f.get("time_boot_ms"),
                            "meaning": "ground command, not actual collective" if direction == "tx" else "vehicle report",
                        })
                        if key in ("RAWES_COL", "RAWES_THR") and direction == "tx":
                            column = "commanded_" + key
                            row[column] = value
                            stats[column].append(value)
                            keep = True
            if keep:
                writer.writerow(row)
    if not sources.get(str(("rx", 1, 1))):
        raise ValueError(f"No vehicle RX sys1/comp1 in {path}")
    if header is None or trailer is None:
        raise ValueError(f"Incomplete export framing: {path}")
    dump(out / "changes.json", changes)
    dump(out / "timing_events.json", events)
    with (out / "collective_plateaus.csv").open("w", newline="", encoding="utf-8") as target:
        keys = ["start_receipt_elapsed_s", "end_receipt_elapsed_s", "collective", "samples", "observed_duration_s"]
        writer = csv.DictWriter(target, fieldnames=keys)
        writer.writeheader()
        for plateau in plateaus:
            plateau["observed_duration_s"] = plateau["end_receipt_elapsed_s"] - plateau["start_receipt_elapsed_s"]
            if plateau["observed_duration_s"] >= .25:
                writer.writerow(plateau)
    with (out / "seconds.csv").open("w", newline="", encoding="utf-8") as target:
        writer = csv.writer(target)
        writer.writerow(["receipt_elapsed_s", "motor_rpm_median", "motor_rpm_min", "motor_rpm_max", "controller_OL_COL_latched_median", "controller_OL_COL_latched_min", "controller_OL_COL_latched_max"])
        for second, values in sorted(bins.items()):
            writer.writerow([second] + [
                fn(values[key]) if values[key] else ""
                for key in ("rpm", "collective") for fn in (np.median, min, max)
            ])
    windows = []
    for t in range(int(header["elapsed_ns"] / 1e9) - 20):
        values = [bins[s] for s in range(t, t + 20)]
        if any(not v["rpm"] or not v["collective"] for v in values):
            continue
        rpm = np.array([np.median(v["rpm"]) for v in values])
        col = np.array([np.median(v["collective"]) for v in values])
        relative = float((np.quantile(rpm, .95) - np.quantile(rpm, .05)) / max(np.median(rpm), 1))
        turns = float(np.sum(rpm) / RATIO / 60)
        if relative < .08 and np.ptp(col) >= .02 and turns >= 10:
            windows.append({"receipt_elapsed_start_s": t, "receipt_elapsed_end_s": t + 20, "motor_rpm_median": float(np.median(rpm)), "rpm_p05_p95_relative_span": relative, "controller_OL_COL_latched_min": float(col.min()), "controller_OL_COL_latched_max": float(col.max()), "estimated_revolutions_assuming_10_88": turns})
    windows.sort(key=lambda w: (w["rpm_p05_p95_relative_span"], -w["controller_OL_COL_latched_max"] + w["controller_OL_COL_latched_min"]))
    selected = []
    for window in windows:
        if all(abs(window["receipt_elapsed_start_s"] - old["receipt_elapsed_start_s"]) >= 20 for old in selected):
            selected.append(window)
        if len(selected) == 12:
            break
    return {
        "available": True, "export_record_count": n, "trailer_record_count": trailer["record_count"],
        "record_count_validated": True, "source_counts": sources,
        "message_counts": message_counts, "experiment_metadata": header,
        "summary": {k: summary(v) for k, v in stats.items()},
        "receipt_epoch_seconds_minus_vehicle_boot_seconds": {k: summary(v) for k, v in clock_offsets.items()},
        "clock_note": "Receipt timestamps are LinkHub epoch nanoseconds. Vehicle boot milliseconds and DEBUG_FLOAT_ARRAY boot microseconds are not Unix time. RPM has no embedded vehicle timestamp: exported journal_vehicle_boot_milliseconds is the journal clock context (often last_observed), NOT an exact RPM sample clock. TX time_boot_ms is sender time, never used as vehicle time.",
        "series_path": str(series_path), "changes_path": str(out / "changes.json"),
        "timing_events_path": str(out / "timing_events.json"), "seconds_path": str(out / "seconds.csv"),
        "collective_plateaus_path": str(out / "collective_plateaus.csv"),
        "prioritized_20_second_windows": selected,
        "window_selection": "All 20 one-second bins require latched controller OL_COL and RPM; p05-p95 RPM variation <8%, controller-value span >=0.02 and >=10 estimated revolutions. These candidate windows need the follow-up active-output corroboration. Receipt-clock windows, not video-aligned.",
    }


def video(path: Path, out: Path) -> dict[str, Any]:
    probe = subprocess.run(["ffprobe", "-v", "error", "-show_format", "-show_streams", "-of", "json", str(path)], capture_output=True, text=True, check=True)
    meta = json.loads(probe.stdout)
    stream = next(s for s in meta["streams"] if s["codec_type"] == "video")
    packet_path = out / f"{path.stem}_timestamps.csv"
    process = subprocess.Popen(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_packets", "-show_entries", "packet=pts_time,duration_time,flags", "-of", "csv=p=0", str(path)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if process.stdout is None or process.stderr is None:
        raise RuntimeError("ffprobe output pipes were not created")
    pts = []
    with packet_path.open("w", newline="", encoding="utf-8") as target:
        writer = csv.writer(target)
        writer.writerow(["packet_index", "source_pts_s", "packet_duration_s", "flags"])
        for index, line in enumerate(process.stdout):
            fields = next(csv.reader([line.strip()]))
            pts.append(float(fields[0]))
            writer.writerow([index] + fields)
    stderr = process.stderr.read()
    if process.wait():
        raise RuntimeError(f"ffprobe failed for {path}: {stderr}")
    delta = np.diff(pts)
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {path}")
    samples = []
    thumbs = []
    requested_indices = {
        int(np.searchsorted(pts, pts[0] + fraction * (pts[-1] - pts[0]))): fraction
        for fraction in (.03, .15, .32, .5, .7, .9)
    }
    decoded_count = 0
    max_error = 0
    while cap.grab():
        index = decoded_count
        decoded_count += 1
        observed = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000 + pts[0]
        if index >= len(pts):
            raise RuntimeError(f"More decoded frames than timestamped packets: {path}")
        error = abs(pts[index] - observed)
        max_error = max(max_error, error)
        if error > .0011:
            raise RuntimeError(f"Decoder timestamp mismatch: {path}, frame {index}: {observed} vs {pts[index]}")
        if index not in requested_indices:
            continue
        fraction = requested_indices[index]
        success, frame = cap.retrieve()
        if not success:
            raise RuntimeError(f"Cannot retrieve {path} at {observed}")
        samples.append({"source_packet_index": index, "source_pts_s": pts[index], "opencv_decoded_pts_s": observed, "pts_error_s": error})
        small = cv2.resize(frame, (640, 360))
        cv2.rectangle(img=small, pt1=(0, 0), pt2=(640, 32), color=(0, 0, 0), thickness=-1)
        cv2.putText(img=small, text=f"source PTS {observed:.3f} s", org=(10, 23), fontFace=cv2.FONT_HERSHEY_SIMPLEX, fontScale=.65, color=(255, 255, 255), thickness=1)
        thumbs.append(small)
        if fraction == .5 and not cv2.imwrite(str(out / f"{path.stem}_middle.jpg"), frame):
            raise RuntimeError("Cannot write source frame")
    cap.release()
    if decoded_count != len(pts):
        raise RuntimeError(f"Decoded {decoded_count} frames vs {len(pts)} packets: {path}")
    sheet = np.vstack([np.hstack(thumbs[:3]), np.hstack(thumbs[3:])])
    sheet_path = out / f"{path.stem}_contact.jpg"
    if not cv2.imwrite(str(sheet_path), sheet):
        raise RuntimeError(f"Cannot write {sheet_path}")
    return {
        "path": str(path), "width": stream["width"], "height": stream["height"],
        "nominal_fps": stream["avg_frame_rate"], "time_base": stream["time_base"],
        "container_duration_s": float(meta["format"]["duration"]) if "duration" in meta["format"] else None,
        "container_finalized": "duration" in meta["format"],
        "ffprobe_packet_warnings": stderr.strip(),
        "packet_count": len(pts), "first_source_pts_s": pts[0], "last_source_pts_s": pts[-1],
        "decoded_frame_count": decoded_count, "max_decoder_packet_timestamp_error_s": max_error,
        "source_pts_span_s": pts[-1] - pts[0], "timestamp_deltas_s": summary(delta),
        "nonpositive_deltas": int(np.count_nonzero(delta <= 0)),
        "gaps_over_100_milliseconds": int(np.count_nonzero(delta > .1)),
        "gaps_over_250_milliseconds": int(np.count_nonzero(delta > .25)),
        "effective_mean_fps": (len(pts) - 1) / (pts[-1] - pts[0]),
        "timestamp_basis": "ffprobe packet PTS (VP9 has no B frames); all sequential OpenCV decoded timestamps plus first source PTS verified against packet PTS. Sequential decoding avoids OpenCV seeking failure caused by nominal 1000 FPS on variable-rate WebM. Never frame index / nominal FPS.",
        "format_tags": meta["format"].get("tags"), "stream_tags": stream.get("tags"),
        "timestamps_path": str(packet_path), "contact_sheet_path": str(sheet_path),
        "middle_frame_path": str(out / f"{path.stem}_middle.jpg"), "contact_samples": samples,
        "video_clock_link": "No epoch start inferred from experiment start; inspect timing_events and metadata. Container PTS alone does not establish capture start or inter-camera synchronization.",
    }


def visual_review(entry: dict[str, Any]) -> None:
    """Manual observations of every generated contact sheet, not a detector."""
    for v in entry["videos"]:
        frontal = "d5804724" in v["path"]
        v["visually_reviewed"] = True
        v["camera_view"] = "frontal_oblique_axial" if frontal else "side_edge_on"
        v["visual_evidence"] = {
            "method": "Human/assistant visual inspection of all six timestamped source-frame samples per video, plus full-resolution middle frames for step-collective and final sweep.",
            "identity_caution": "Four colored root sleeves visible (blue, red, two yellow); color alone cannot distinguish the two yellow blades. Handwritten blade numbers are not consistently legible; permanent per-blade identity not established.",
            "approximate_source_pixel_coordinates": True,
            "origin": "top left; ROI boxes [x_min, y_min, x_max, y_max], in original 1920x1080 pixels",
        }
        if frontal:
            v["detector_geometry"] = {
                "orientation": "Looks roughly along rotor axis, slightly oblique/upward; four-arm cross and red circular electronics plate seen face-on. Rotor disk fills and exceeds frame.",
                "hub_center_xy_approx": [815, 600],
                "hub_search_roi_xyxy": [600, 400, 1100, 850],
                "root_tracking_annulus_radius_px": [240, 850],
                "right_sector_root_blade_roi_xyxy": [1080, 170, 1900, 900],
                "hints": "Fit phase from central cross/carbon arms first; phase-gate colored root sleeves in annulus for blade-specific tracking. Tips leave frame, roots also clip at top/bottom. Perspective, blur, duplicate yellow color and hub wobble require tracking, not four identical fixed boxes.",
            }
        else:
            v["detector_geometry"] = {
                "orientation": "Near edge-on perpendicular to shaft; support shaft enters from left, rotor plane nearly vertical near x=1020, front linkage protrudes right.",
                "shaft_hub_center_xy_approx": [1090, 635],
                "hub_search_roi_xyxy": [930, 540, 1170, 730],
                "upper_root_roi_xyxy": [950, 340, 1150, 560],
                "lower_root_roi_xyxy": [950, 730, 1150, 940],
                "blade_sweep_roi_xyxy": [940, 0, 1430, 1080],
                "hints": "Upper/lower root crossings against wall/door offer repeatable phase gates. Rotor plane collapses azimuth: front/back overlap; phase must come from temporal continuity or frontal view. Out-of-plane blade sweep extends right and clips top/bottom. Exclude bright window, shaft and bench lamp.",
            }
        folder = Path(entry["path"]).name
        if folder in ("20261202T113953Z_collective_69de8071", "20261202T114040Z_collect-sweep_d6f8693f"):
            v["ten_complete_revolutions"] = {"status": "no", "evidence": "Every sampled frame shows same stationary rotor orientation; all saved RX sys1/comp1 RPM.rpm1 readings are zero."}
        elif folder == "20261202T114153Z_sweep-collective_878d5da2":
            v["ten_complete_revolutions"] = {"status": "not_demonstrated", "evidence": "227-second recording is long enough in principle, but six contact samples show unchanged stationary rotor and no saved MAVLink export exists. Do not rank as a rotating run."}
        else:
            v["ten_complete_revolutions"] = {"status": "yes_recording_long_enough", "evidence": "Changing blade phase visible in contact sheet plus sustained nonzero saved motor RPM. Prioritized 20-second telemetry windows imply 17-24 revolutions using user-supplied 10.88 ratio; video/telemetry epoch alignment still unestablished."}
        tel_duration = entry["telemetry"].get("experiment_metadata", {}).get("elapsed_ns")
        v["video_pts_span_minus_experiment_duration_s"] = v["source_pts_span_s"] - tel_duration / 1e9 if tel_duration else None
        v["timing_link_conclusion"] = "No camera start/stop epoch, timestamp mapping, or shared synchronization event found in saved metadata or journal export diagnostic events. Duration excess is not a justified start offset. Cross-camera PTS origins must not be equated."


def servo_collective(raw: Sequence[float], params: dict[str, Any] | None) -> float | None:
    """Linear H3 inverse; returns output-command reconstruction, never feedback."""
    if not params:
        return None
    expected = {"H_SW_TYPE": 3, "H_SW_LIN_SVO": 0, "H_COL_MIN": 1300, "H_COL_MAX": 1650}
    if any(params.get(k) != v for k, v in expected.items()):
        raise ValueError(f"Unreviewed swash configuration: {params}")
    normalized = []
    for i, pwm in enumerate(raw, 1):
        prefix = f"SERVO{i}_"
        if params[prefix + "FUNCTION"] != 32 + i:
            raise ValueError("Swash output mapping changed")
        # Heli swash output PWM is trim shifted; RC angle-channel piecewise
        # MIN/TRIM/MAX normalization is empirically inconsistent with this log.
        signed = (pwm - params[prefix + "TRIM"]) / 500
        if params[prefix + "REVERSED"]:
            signed = -signed
        normalized.append((signed + 1) / 2)
    mixed = sum(normalized) / 3
    if params["H_SW_COL_DIR"] == 1:
        mixed = 1 - mixed
    return (mixed * 1000 + 1000 - params["H_COL_MIN"]) / (params["H_COL_MAX"] - params["H_COL_MIN"])


def semantic_followup(inventory: dict[str, Any], root: Path) -> list[dict[str, Any]]:
    mode_semantics = {
        "RAWES_THR": "Ground TX named value is latched into _nv_floats and copied to _ic_thrust every Lua update (lines 1720-1745). No age expiry. ic_thrust_or_default() returns it or _last_thrust. It is an input/seed, not servo feedback.",
        "0_none": "No OL_COL writer. Mode-0 disarmed neutral RC hold changes outputs while previously set OL_COL and bit4096 persist.",
        "1_steady": "run_flight writes OL_COL=_last_thrust on its normal control path. RAWES_THR is seed/feedforward, not necessarily final output. Early returns need output corroboration.",
        "2_acro_manual": "RAWES_COL controls normalized RC3 passthrough. No OL_COL writer; prior OL_COL is stale. RAWES_THR can seed temporary guided-entry hold, not normal manual collective.",
        "3_passive": "run_passive_mode writes OL_COL=ic_thrust_or_default() each tick, including _passive_enabled=false branch which returns BEFORE sending a guided target. Thus even a freshly written OL_COL alone does not prove actuator application. Enabled hold calls vehicle API with that thrust; acceptance still requires GUIDED/armed and output evidence.",
        "4_landing": "Unimplemented; no OL_COL writer.",
        "5_takeoff": "Normal takeoff path writes OL_COL=_to_last_thrust; RAWES_THR is initial/pre-GPS seed. Early returns can leave OL_COL stale.",
        "6_collective": "Fresh finite RAWES_COL (timeout protected) overrides RC3 while disarmed. Does not write OL_COL; prior OL_COL is stale.",
        "validity": "_diag_nvf is initialized once and never cleared; mask bit4096 means OL_COL has been set since script startup, not this tick. Diagnostic receipt freshness is not semantic freshness.",
    }
    results = []
    for entry in inventory["experiments"]:
        folder = Path(entry["path"])
        out = root / folder.name
        tel = entry["telemetry"]
        if not tel["available"]:
            entry["collective_semantics"] = {"available": False, "reason": "No saved MAVLink export, no captured Lua or parameter snapshot"}
            results.append({"experiment_path": str(folder), **entry["collective_semantics"]})
            continue
        saved = folder / "parameters.json"
        params = {p["name"]: p["value"] for p in json.loads(saved.read_text())["parameters"]} if saved.exists() else None
        capture = entry["captured_schema"]
        start = tel["experiment_metadata"]["started_at_ns"]
        state = {"armed": False, "ap_mode": None, "rawes_mode": None, "thr": None, "col": None, "diag": None, "diag_receipt": None, "target": None, "rpm": None}
        current = []
        diagnostics = Counter()
        recorder = []
        transitions = []
        param_changes = []
        expected_params = {k: v for k, v in (params or {}).items() if k.startswith(("H_SW", "H_COL", "SERVO1_", "SERVO2_", "SERVO3_"))}
        prev_emit = -1e30
        count = 0
        for kind, r in records(folder / "mavlog.json"):
            if kind != "record":
                continue
            count += 1
            d = r.get("data", {})
            receipt = r["ingest_time_ns"]
            t = (receipt - start) / 1e9
            if r["kind"] == "diagnostic.event":
                if re.search(r"video|camera|recorder|recording", json.dumps(d), re.I):
                    recorder.append({"receipt_epoch_ns": receipt, "receipt_elapsed_s": t, "source_wall_time_ns": d.get("source_wall_time_ns"), "event": d.get("event"), "source": d.get("source"), "fields": d.get("fields"), "message": d.get("message")})
                continue
            if not r["kind"].startswith("mavlink."):
                continue
            f = d.get("fields", {})
            name = d.get("message_name")
            rx = (d.get("direction"), d.get("system_id"), d.get("component_id")) == ("rx", 1, 1)
            tx = d.get("direction") == "tx"
            if tx and name == "NAMED_VALUE_FLOAT":
                key = f.get("name", "").rstrip("\0")
                if key in ("RAWES_THR", "RAWES_COL"):
                    state["thr" if key == "RAWES_THR" else "col"] = f["value"]
            if rx and name == "PARAM_VALUE":
                key = f.get("param_id", "").rstrip("\0")
                if key == "RAWES_MODE":
                    mode = int(f["param_value"])
                    if mode != state["rawes_mode"]:
                        state["rawes_mode"] = mode
                        transitions.append({"receipt_elapsed_s": t, "receipt_epoch_ns": receipt, "RAWES_MODE": mode, "evidence": "RX PARAM_VALUE"})
                if key in expected_params and f["param_value"] != expected_params[key]:
                    param_changes.append({"receipt_elapsed_s": t, "parameter": key, "snapshot_value": expected_params[key], "rx_value": f["param_value"]})
            if not rx:
                continue
            if name == "HEARTBEAT":
                base = f["base_mode"]
                state["armed"] = "MAV_MODE_FLAG_SAFETY_ARMED" in base if isinstance(base, str) else bool(base & 128)
                state["ap_mode"] = f["custom_mode"]
            elif name == "STATUSTEXT":
                match = re.search(r"RAWES: mode (\d+) ", f.get("text", ""))
                if match and int(match[1]) != state["rawes_mode"]:
                    state["rawes_mode"] = int(match[1])
                    transitions.append({"receipt_elapsed_s": t, "receipt_epoch_ns": receipt, "RAWES_MODE": int(match[1]), "evidence": "RX STATUSTEXT"})
                if re.search(r"video|camera|recorder|recording", f.get("text", ""), re.I):
                    recorder.append({"receipt_epoch_ns": receipt, "receipt_elapsed_s": t, "source": "RX STATUSTEXT", "fields": f})
            elif name == "RPM":
                state["rpm"] = f["rpm1"]
            elif name == "ATTITUDE_TARGET":
                state["target"] = f.get("thrust")
            elif name == "DEBUG_FLOAT_ARRAY" and f.get("name", "").rstrip("\0") == "RAWES_DIAG":
                if capture and int(f["data"][0]) & capture["OL_COL_bit"]:
                    state["diag"] = f["data"][capture["OL_COL_index"]]
                    state["diag_receipt"] = t
                    label = "passive_mode3_current_input_not_output_proof" if state["rawes_mode"] == 3 else "stale_or_other_mode_not_applied_collective"
                    diagnostics[label] += 1
            elif name == "SERVO_OUTPUT_RAW" and f.get("port") == 0 and t - prev_emit >= .1:
                prev_emit = t
                raw = [f[f"servo{i}_raw"] for i in (1, 2, 3)]
                fraction = servo_collective(raw, params)
                active = state["armed"] and state["ap_mode"] == 20 and state["rawes_mode"] == 3
                diag = state["diag"]
                row = {
                    "receipt_epoch_ns": receipt, "receipt_elapsed_s": t,
                    "vehicle_time_microseconds": f["time_usec"],
                    "servo1_pwm_microseconds": raw[0], "servo2_pwm_microseconds": raw[1], "servo3_pwm_microseconds": raw[2],
                    "mean_output_pwm_microseconds": sum(raw) / 3,
                    "output_collective_reconstructed_fraction": fraction,
                    "output_collective_basis": "linear_H3_trim_shift_inverse_not_position_feedback" if params else "no_snapshot_absolute_fraction_unknown",
                    "controller_OL_COL_latched": diag,
                    "OL_COL_receipt_age_s": t - state["diag_receipt"] if state["diag_receipt"] is not None else None,
                    "commanded_RAWES_THR": state["thr"], "commanded_RAWES_COL": state["col"],
                    "ap_attitude_target_thrust": state["target"],
                    "RAWES_MODE_last_observed": state["rawes_mode"], "armed_last_observed": state["armed"],
                    "AP_mode_last_observed": state["ap_mode"], "active_passive_hold": active,
                    "motor_rpm_last_receipt": state["rpm"],
                    "output_minus_OL_COL": fraction - diag if fraction is not None and diag is not None else None,
                }
                current.append(row)
        if count != tel["trailer_record_count"]:
            raise ValueError("Follow-up export record count changed")
        if param_changes:
            raise ValueError(f"Swash calibration changed during run: {param_changes}")
        export = out / "collective_output.csv"
        with export.open("w", newline="", encoding="utf-8") as target:
            writer = csv.DictWriter(target, fieldnames=list(current[0]))
            writer.writeheader()
            writer.writerows(current)
        active_rows = [r for r in current if r["active_passive_hold"]]
        # Report observed active state runs; heartbeat/mode delivery adds boundary uncertainty.
        intervals = []
        for r in active_rows:
            if intervals and r["receipt_elapsed_s"] - intervals[-1]["last_receipt_elapsed_s"] <= .35:
                intervals[-1]["last_receipt_elapsed_s"] = r["receipt_elapsed_s"]
            else:
                intervals.append({"first_receipt_elapsed_s": r["receipt_elapsed_s"], "last_receipt_elapsed_s": r["receipt_elapsed_s"]})
        changes = json.loads((out / "changes.json").read_text())
        thr = [c for c in changes if c["name"] == "RAWES_THR" and c["source"].startswith("tx:")]
        plateaus = []
        for i, c in enumerate(thr):
            begin = c["elapsed_s"]
            end = thr[i + 1]["elapsed_s"] if i + 1 < len(thr) else tel["experiment_metadata"]["elapsed_ns"] / 1e9
            rows = [r for r in active_rows if begin + .3 <= r["receipt_elapsed_s"] < end - .1]
            if not rows:
                continue
            output = [r["output_collective_reconstructed_fraction"] for r in rows]
            pwm = [r["mean_output_pwm_microseconds"] for r in rows]
            plateaus.append({
                "command_receipt_epoch_ns": c["receipt_epoch_ns"], "command_receipt_elapsed_s": begin,
                "next_command_receipt_elapsed_s": end, "commanded_RAWES_THR": c["value"],
                "active_output_first_receipt_s": rows[0]["receipt_elapsed_s"], "active_output_last_receipt_s": rows[-1]["receipt_elapsed_s"],
                "samples": len(rows), "output_fraction_median": float(np.median(output)),
                "output_fraction_p05": float(np.quantile(output, .05)), "output_fraction_p95": float(np.quantile(output, .95)),
                "median_output_minus_command": float(np.median(output)) - c["value"],
                "mean_pwm_median_microseconds": float(np.median(pwm)),
                "motor_rpm_median": float(np.median([r["motor_rpm_last_receipt"] for r in rows if r["motor_rpm_last_receipt"] is not None])),
                "semantics": "TX command plateau corroborated by RX output commands; no physical-position sensor",
            })
        plateau_path = out / "sweep_plateaus.csv"
        with plateau_path.open("w", newline="", encoding="utf-8") as target:
            fields = list(plateaus[0]) if plateaus else ["command_receipt_elapsed_s", "commanded_RAWES_THR", "semantics"]
            writer = csv.DictWriter(target, fieldnames=fields)
            writer.writeheader()
            writer.writerows(plateaus)
        event_path = out / "recorder_events.json"
        dump(event_path, {"matching_saved_events": recorder, "matching_event_count": len(recorder), "searched": "All diagnostic.event payloads and vehicle RX STATUSTEXT in saved mavlog.json; video/camera/recorder/recording keywords", "video_epoch_mapping": "none found" if not recorder else "inspect matched fields; do not assume event receipt equals capture epoch"})
        errors = [r["output_minus_OL_COL"] for r in active_rows if r["output_minus_OL_COL"] is not None and r["OL_COL_receipt_age_s"] < .2]
        result = {
            "experiment_path": str(folder), "captured_mode_semantics": mode_semantics if capture else None,
            "mode_transitions": transitions, "observed_active_receipt_intervals": intervals,
            "active_interval_definition": "Last observed armed HEARTBEAT, AP custom_mode=20 (GUIDED_NOGPS), RAWES_MODE=3 observed via RX PARAM_VALUE or Lua STATUSTEXT. Boundaries are receipt-clock observations, not exact onboard switch times.",
            "interval_gap_caution": "Intervals split on output-observation gaps greater than 0.35 seconds; such gaps are missing observations, NOT proof the controller became inactive.",
            "diagnostic_classification_counts": diagnostics,
            "mixer_snapshot": expected_params or None,
            "mixer_change_observations": param_changes,
            "inverse_formula_this_configuration": "(mean(servo1,servo2,servo3)-1275)/350; H3 cyclic sums cancel, H_SW_COL_DIR=1 and all SERVO*_REVERSED=1 cancel. Uses additive TRIM=1475 and symmetric 500-microsecond output scale; do not use piecewise RC MIN/TRIM/MAX normalization." if params else None,
            "inverse_evidence": "Repository simulation/swashplate.py documents linear H3 mixing; saved mixer snapshot supplies direction, trim and endpoints. Additive-trim model independently checked against active RX OL_COL and output responses. No captured firmware C++ source or physical position feedback: reconstructed output command, not verified blade angle.",
            "output_minus_OL_COL_active_summary": summary(errors),
            "all_servo_output_ranges_microseconds": {f"servo{i}": summary([r[f"servo{i}_pwm_microseconds"] for r in current]) for i in (1, 2, 3)},
            "sweep_command_plateau_count": len(plateaus),
            "sweep_plateau_command_error_summary": summary([p["median_output_minus_command"] for p in plateaus]),
            "current_output_path": str(export), "sweep_plateaus_path": str(plateau_path),
            "export_usage": "Use sweep_plateaus.csv for settled command plateaus corroborated by active RX servo-output samples, with 0.3-second post-command and 0.1-second pre-next-command margins. Old collective_plateaus.csv is diagnostic-value constancy only, may include stale/inactive values and is NOT an actual-output plateau table.",
            "recorder_events_path": str(event_path), "recorder_event_count": len(recorder),
            "stale_warning": "Outside observed active mode-3 hold, OL_COL is command/state-only or stale. In mode0 outputs converge to 1475/1475/1475 (reconstructed 0.571429 when snapshot available), regardless of retained OL_COL. Raw SERVO_OUTPUT_RAW packets report commanded electrical outputs, NOT measured physical servo position.",
        }
        dump(out / "collective_semantics.json", result)
        entry["collective_semantics"] = result
        results.append(result)
    dump(root / "collective_semantics.json", {"experiments": results})
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("experiments"))
    parser.add_argument("--out", type=Path, default=Path("videoanalysis") / "inventory")
    parser.add_argument("--reuse-validated-videos", action="store_true", help="Reuse previously fully decoded video inventories, checking saved output paths exist.")
    parser.add_argument("--semantics-only", action="store_true", help="Update saved inventory semantics and compact servo corroboration without decoding videos again.")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.semantics_only:
        inventory = json.loads((args.out / "inventory.json").read_text())
        semantic_followup(inventory, args.out)
        # Clean cutover: old diagnostic labels must not imply actual feedback.
        def accurate_labels(value: Any) -> Any:
            match value:
                case dict():
                    return {k.replace("actual_OL_COL", "controller_OL_COL_latched"): accurate_labels(v) for k, v in value.items()}
                case list():
                    return [accurate_labels(v) for v in value]
                case str():
                    return value.replace("actual valid OL_COL", "latched controller OL_COL (not servo feedback)").replace("actual collective span", "controller-value span")
                case _:
                    return value
        inventory = accurate_labels(inventory)
        for e in inventory["experiments"]:
            out = args.out / Path(e["path"]).name
            for v in e["videos"]:
                v["quantitative_measurement_source"] = v["camera_view"] == "side_edge_on"
                v["approved_use"] = "Quantitative measurement source" if v["quantitative_measurement_source"] else "Identity/layout corroboration only; user excludes low-frame-rate frontal quantitative tracking"
            for name in ("telemetry.csv", "seconds.csv"):
                p = out / name
                if p.exists():
                    replacement = out / (name + ".new")
                    with p.open(encoding="utf-8", newline="") as src, replacement.open("w", encoding="utf-8", newline="") as dst:
                        dst.write(src.readline().replace("actual_OL_COL", "controller_OL_COL_latched"))
                        for line in src:
                            dst.write(line)
                    replacement.replace(p)
            p = out / "collective_plateaus.csv"
            if p.exists():
                lines = p.read_text(encoding="utf-8").splitlines()
                lines[0] = lines[0].replace(",collective,", ",controller_OL_COL_latched,")
                p.write_text("\n".join(lines) + "\n", encoding="utf-8")
            dump(out / "inventory.json", e)
        dump(args.out / "inventory.json", inventory)
        priorities = accurate_labels(json.loads((args.out / "priorities.json").read_text()))
        priorities["collective_semantics_report_path"] = str(args.out / "collective_semantics.json")
        priorities["critical_findings"].append("Sweep corroboration is now in collective_output.csv and sweep_plateaus.csv. OL_COL labels explicitly mean latched controller values; RX output inversion reports electrical output commands, never physical-position feedback. See collective_semantics.json for active intervals and validation residuals.")
        priorities["critical_findings"].append("User selects SIDE videos only for quantitative measurements. Frontal contact sheets are identity/layout corroboration only, not a phase or blade-measurement source.")
        priorities["critical_findings"] = list(dict.fromkeys(priorities["critical_findings"]))
        for p in priorities["ranked_experiments"]:
            e = next(e for e in inventory["experiments"] if e["path"] == p["experiment_path"])
            p["collective_semantics"] = e["collective_semantics"]
            for v in p["videos"]:
                original = next(o for o in e["videos"] if o["path"] == v["path"])
                v["quantitative_measurement_source"] = original["quantitative_measurement_source"]
                v["approved_use"] = original["approved_use"]
        dump(args.out / "priorities.json", priorities)
        print(f"Saved semantic follow-up to {args.out}", flush=True)
        return
    inventory = {
        "excluded": EXCLUDED, "motor_to_rotor_ratio_assumption": RATIO,
        "ratio_provenance": "User-supplied 10.88, not independently verified gearing.",
        "experiments": [],
    }
    for folder in sorted(args.root.iterdir()):
        if not folder.is_dir() or folder.name == EXCLUDED:
            continue
        print(f"Inventory {folder}", flush=True)
        out = args.out / folder.name
        out.mkdir(exist_ok=True)
        captured = schema(folder / "scripts" / "rawes.lua")
        entry = {
            "path": str(folder),
            "artifacts": [{"path": str(p), "bytes": p.stat().st_size} for p in sorted(folder.rglob("*")) if p.is_file()],
            "experiment_text": (folder / "experiment.txt").read_text(encoding="utf-8"),
            "snapshot": json.loads((folder / "snapshot.json").read_text(encoding="utf-8")),
            "captured_schema": captured,
        }
        param = folder / "parameters.json"
        if param.exists():
            saved = json.loads(param.read_text(encoding="utf-8"))
            entry["relevant_parameters"] = {
                p["name"]: p["value"] for p in saved["parameters"]
                if p["name"].startswith(("RAWES", "H_COL", "H_CYC", "H_FLYBAR", "H_SV", "IM_ACRO", "SERVO9"))
            }
        entry["telemetry"] = telemetry(folder, out, captured)
        entry["videos"] = []
        prior_path = out / "inventory.json"
        prior = json.loads(prior_path.read_text(encoding="utf-8")) if args.reuse_validated_videos and prior_path.exists() else {}
        previous_videos = {v["path"]: v for v in prior.get("videos", [])}
        for path in sorted(folder.glob("*.webm")):
            print(f"  Video {path.name}", flush=True)
            cached = previous_videos.get(str(path))
            if cached and cached.get("decoded_frame_count") == cached["packet_count"]:
                for key in ("timestamps_path", "contact_sheet_path", "middle_frame_path"):
                    if not Path(cached[key]).exists():
                        raise ValueError(f"Missing validated output: {cached[key]}")
                cached.setdefault("container_finalized", True)
                cached.setdefault("ffprobe_packet_warnings", "")
                entry["videos"].append(cached)
            else:
                entry["videos"].append(video(path, out))
        visual_review(entry)
        dump(out / "inventory.json", entry)
        inventory["experiments"].append(entry)
    dump(args.out / "inventory.json", inventory)
    with (args.out / "videos.csv").open("w", newline="", encoding="utf-8") as target:
        keys = ["path", "camera_view", "width", "height", "container_duration_s", "source_pts_span_s", "container_finalized", "packet_count", "effective_mean_fps", "first_source_pts_s", "last_source_pts_s", "nonpositive_deltas", "gaps_over_100_milliseconds", "contact_sheet_path", "timestamps_path"]
        writer = csv.DictWriter(target, fieldnames=keys, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(v for e in inventory["experiments"] for v in e["videos"])
    priorities = {
        "coordinate_convention": "All windows below use LinkHub receipt elapsed seconds relative to experiment.started_at_ns, not video PTS.",
        "critical_findings": [
            "All 12 videos are 1920x1080 VP9. d5804724 is frontal-oblique axial, fd149bea is side-edge-on (visually inspected).",
            "The 3 experiments with captured scripts share SHA256 78b6953e670f605f19c02bff9faf0077a1771e291198cac644dcedf91fd39bdd. OL_COL=data[13], validity bit=4096. Diagnostic state is never cleared: validity does not prove freshness.",
            "Controller OL_COL is requested normalized thrust, not measured blade pitch. Active sweeps are sent as TX RAWES_THR; TX RAWES_COL stays 0.342 in the rotating runs.",
            "The 113953 and 114040 snapshots failed, provide no captured schema or parameters, and all their RPM readings are zero. raw_diag_data13_unverified is preserved without claiming its field meaning.",
            "The 114153 folder has no mavlog.json, parameters or scripts. Both browser-original WebMs lack finalized duration; d5804724 also warns file ended prematurely, but every timestamped packet decoded successfully.",
            "No saved video-epoch synchronization mapping was found. Videos exceed telemetry experiment durations by up to about 36 seconds; do not infer start offsets from that difference.",
            "At roughly 590 motor RPM / 10.88, 10 seconds is only about 9 rotor revolutions; use >=12 seconds for ten revolutions, preferably 20-second windows.",
        ],
        "ranked_experiments": [],
    }
    ranking = ["20261202T111229Z_step-collective_c1843e3e", "20261202T115143Z_sweep-collective_84a85910", "20261202T104935Z_ok_79c8fa8f", "20261202T113953Z_collective_69de8071", "20261202T114040Z_collect-sweep_d6f8693f", "20261202T114153Z_sweep-collective_878d5da2"]
    for folder in ranking:
        e = next(e for e in inventory["experiments"] if Path(e["path"]).name == folder)
        t = e["telemetry"]
        priorities["ranked_experiments"].append({
            "experiment_path": e["path"],
            "videos": [{"path": v["path"], "view": v["camera_view"], "pts_duration_s": v["source_pts_span_s"], "usable_for_ten_turns": v["ten_complete_revolutions"]} for v in e["videos"]],
            "telemetry_summary": t.get("summary"),
            "prioritized_20_second_windows": t.get("prioritized_20_second_windows", []),
            "exports": {k: v for k, v in t.items() if k.endswith("_path")},
        })
    dump(args.out / "priorities.json", priorities)
    print(f"Saved {args.out / 'inventory.json'}", flush=True)


if __name__ == "__main__":
    main()
