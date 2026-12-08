"""Shared fixed-row blade segmentation and colored-root observations.

Geometry is camera-specific. The original side view is the default geometry;
other views must supply measured image regions rather than reuse it blindly.
"""

from dataclasses import dataclass
from pathlib import Path
from collections.abc import Callable

import cv2
import numpy as np


@dataclass(frozen=True)
class ViewGeometry:
    root_roi: tuple[int, int, int, int] = (730, 350, 1050, 630)
    section_x_range: tuple[int, int] = (350, 1250)
    heights: tuple[int, ...] = (160, 260, 360)
    blade_x_range: tuple[int, int] = (780, 1020)
    root_y_range: tuple[int, int] = (450, 610)
    max_section_width: int = 65
    root_x_range: tuple[int, int] | None = None


ORIGINAL_SIDE_VIEW = ViewGeometry()
DECEMBER_SIDE_VIEW = ViewGeometry(
    root_roi=(900, 280, 1300, 620), section_x_range=(900, 1500),
    blade_x_range=(950, 1430), root_y_range=(350, 580), root_x_range=(980, 1080),
)


def root_in_column(root: dict, geometry: ViewGeometry) -> bool:
    return geometry.root_x_range is None or geometry.root_x_range[0] <= root["x"] <= geometry.root_x_range[1]


def components(mask: np.ndarray, x0: int, y0: int) -> list[tuple[float, float, int]]:
    count, _, stats, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
    found = []
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if 12 <= area <= 2500 and 3 <= w <= 80 and 5 <= h <= 120:
            found.append((float(centers[i, 0] + x0), float(centers[i, 1] + y0), int(area)))
    return found


def root_candidates(frame: np.ndarray, geometry: ViewGeometry = ORIGINAL_SIDE_VIEW) -> list[dict]:
    x0, y0, x1, y1 = geometry.root_roi
    hsv = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    masks = {
        "red": cv2.bitwise_or(cv2.inRange(hsv, (0, 100, 100), (10, 255, 255)),
                              cv2.inRange(hsv, (170, 100, 100), (179, 255, 255))),
        "blue": cv2.inRange(hsv, (98, 100, 65), (130, 255, 255)),
        "yellow": cv2.inRange(hsv, (20, 100, 120), (38, 255, 255)),
    }
    cyan_mask = cv2.inRange(hsv, (75, 70, 80), (100, 255, 255))
    cyan = components(cyan_mask, x0, y0)
    found = []
    for color, mask in masks.items():
        for x, y, area in components(mask, x0, y0):
            supports = [(cx, cy) for cx, cy, _ in cyan if abs(x - cx) < 25 and 8 < y - cy < 45]
            marker = min(supports, key=lambda c: (c[0] - x) ** 2 + (c[1] - y + 25) ** 2) if supports else None
            found.append({"color": color, "x": x, "y": y, "area": area,
                          "cyan_supported": marker is not None, "marker": marker})
    return found


def blade_sections(frame: np.ndarray, white_value: int = 215, wood_saturation: int = 35,
                   geometry: ViewGeometry = ORIGINAL_SIDE_VIEW) -> dict[str, list[dict]]:
    sections = {}
    x0, x1 = geometry.section_x_range
    for height in geometry.heights:
        y0, y1 = height - 12, height + 13
        hsv = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        wood = cv2.inRange(hsv, (10, wood_saturation, 100), (43, 255, 255))
        white = cv2.inRange(hsv, (0, 0, white_value), (179, 65, 255))
        mask = cv2.bitwise_or(wood, white)
        profile = (mask > 0).mean(axis=0)
        active = (profile >= 0.65).astype(np.uint8)
        count, _, stats, _ = cv2.connectedComponentsWithStats(active[None, :], connectivity=8)
        spans = []
        for i in range(1, count):
            left, _, width, _, _ = stats[i]
            if 3 <= width <= 240:
                spans.append({"left": int(left + x0), "right": int(left + width + x0 - 1),
                              "x": float(left + x0 + (width - 1) / 2), "width": int(width)})
        sections[str(height)] = spans
    return sections


def measure_event(event: dict, rows: list[dict], geometry: ViewGeometry = ORIGINAL_SIDE_VIEW) -> None:
    t0 = event["time_seconds"]
    close = [row for row in rows if abs(row["time_seconds"] - t0) <= .065]
    for height in geometry.heights:
        samples = []
        for row in close:
            candidates = [s for s in row["sections"][str(height)]
                          if geometry.blade_x_range[0] < s["x"] < geometry.blade_x_range[1]
                          and s["width"] <= geometry.max_section_width]
            if len(candidates) != 1:
                continue
            samples.append((row["time_seconds"] - t0, candidates[0]["x"], candidates[0]["width"]))
        if len(samples) < 3 or samples[0][0] >= 0 or samples[-1][0] <= 0:
            event[f"x_at_y{height}"] = None
            continue
        data = np.array(samples)
        poly = np.polyfit(data[:, 0], data[:, 1], 2)
        event[f"x_at_y{height}"] = float(poly[2])
        event[f"x_fit_rmse_y{height}"] = float(np.sqrt(np.mean((np.polyval(poly, data[:, 0]) - data[:, 1]) ** 2)))
        event[f"section_width_y{height}"] = float(np.median(data[:, 2]))
        event[f"samples_y{height}"] = len(samples)


def measure_root_reference(event: dict, rows: list[dict], geometry: ViewGeometry) -> None:
    time = event["time_seconds"]
    samples = []
    for row in rows:
        if abs(row["time_seconds"] - time) > .065:
            continue
        candidates = [root for root in row["roots"] if root["color"] == event["color"]
                      and root["cyan_supported"] and root["area"] >= 65 and root_in_column(root, geometry)
                      and geometry.root_y_range[0] <= root["y"] <= geometry.root_y_range[1]]
        if len(candidates) == 1:
            samples.append((row["time_seconds"] - time, candidates[0]["marker"][0]))
    event["root_reference_x_pixels"] = None
    if len(samples) < 3 or samples[0][0] >= 0 or samples[-1][0] <= 0:
        return
    values = np.array(samples)
    slope, intercept = np.polyfit(values[:, 0], values[:, 1], 1)
    residual = float(np.sqrt(np.mean((slope * values[:, 0] + intercept - values[:, 1]) ** 2)))
    event["root_reference_fit_rmse_pixels"] = residual
    if residual <= 2:
        event["root_reference_x_pixels"] = float(intercept)


def fixed_phase_events(rows: list[dict], geometry: ViewGeometry = ORIGINAL_SIDE_VIEW) -> list[dict]:
    events = []
    for color in ("red", "blue", "yellow"):
        groups, current = [], []
        for row in rows:
            candidates = [root for root in row["roots"] if root["color"] == color
                          and geometry.root_y_range[0] <= root["y"] <= geometry.root_y_range[1]
                          and root_in_column(root, geometry)
                          and root["area"] >= 65 and root["cyan_supported"]]
            if not candidates:
                continue
            root = min(candidates, key=lambda candidate: candidate["marker"][1])
            point = {"time": row["time_seconds"], "root": root, "frame": row["frame"]}
            if current and point["time"] - current[-1]["time"] > .13:
                groups.append(current)
                current = []
            current.append(point)
        if current:
            groups.append(current)
        for group in groups:
            if len(group) < 6 or not .16 <= group[-1]["time"] - group[0]["time"] <= .9:
                continue
            minimum = min(group, key=lambda point: point["root"]["marker"][1])
            t0 = minimum["time"]
            points = [point for point in group if abs(point["time"] - t0) <= .10]
            if len(points) < 5 or points[0]["time"] >= t0 or points[-1]["time"] <= t0:
                continue
            time = np.array([point["time"] - t0 for point in points])
            y = np.array([point["root"]["marker"][1] for point in points])
            poly = np.polyfit(time, y, 2)
            if poly[0] <= 0:
                continue
            dt = -poly[1] / (2 * poly[0])
            residual = float(np.sqrt(np.mean((np.polyval(poly, time) - y) ** 2)))
            if abs(dt) > .06 or residual > 2:
                continue
            events.append({"color": color, "time_seconds": t0 + float(dt),
                           "frame": minimum["frame"], "root_y_fit_rmse_pixels": residual,
                           "root_curvature": float(poly[0]), "root_y": float(np.polyval(poly, dt))})
    events.sort(key=lambda event: event["time_seconds"])
    unique = [event for event in events if event["color"] != "yellow"]
    for event in events:
        event["blade"] = event["color"]
        if event["color"] == "yellow":
            before = [other for other in unique if 0 < event["time_seconds"] - other["time_seconds"] < .55]
            after = [other for other in unique if 0 < other["time_seconds"] - event["time_seconds"] < .55]
            event["blade"] = "yellow_unresolved"
            if before and after and before[-1]["color"] != after[0]["color"]:
                event["blade"] = "yellow_after_" + before[-1]["color"]
        measure_event(event, rows, geometry)
    return events


def connector_visits(rows: list[dict], color: str, geometry: ViewGeometry = ORIGINAL_SIDE_VIEW,
                     minimum_y_range: tuple[float, float] = (470, 535),
                     can_bridge_gap: Callable[[float, float], bool] | None = None) -> list[dict]:
    groups, current = [], []
    for row in rows:
        candidates = [root for root in row["roots"] if root["color"] == color
                      and geometry.root_y_range[0] <= root["y"] <= geometry.root_y_range[1] + 10
                      and root_in_column(root, geometry)
                      and root["area"] >= 65]
        if not candidates:
            continue
        root = max(candidates, key=lambda candidate: candidate["area"])
        point = {"time": row["time_seconds"], "frame": row["frame"], "root": root}
        if (current and point["time"] - current[-1]["time"] > .2
                and (can_bridge_gap is None or not can_bridge_gap(current[-1]["time"], point["time"]))):
            groups.append(current)
            current = []
        current.append(point)
    if current:
        groups.append(current)
    visits = []
    for group in groups:
        if len(group) < 6:
            continue
        supported = [point for point in group if point["root"]["cyan_supported"]]
        if not supported:
            continue
        minimum = min(supported, key=lambda point: point["root"]["y"])
        time, ymin = minimum["time"], minimum["root"]["y"]
        before = [point for point in group if point["time"] < time]
        after = [point for point in group if point["time"] > time]
        if not before or not after or not minimum_y_range[0] <= ymin <= minimum_y_range[1]:
            continue
        if max(point["root"]["y"] for point in before) - ymin < 20:
            continue
        if max(point["root"]["y"] for point in after) - ymin < 20:
            continue
        if not any(point["root"]["cyan_supported"] and abs(point["time"] - time) < .1 for point in group):
            continue
        visits.append({"color": color, "time_seconds": time, "frame": minimum["frame"],
                       "minimum_y": ymin, "start_seconds": group[0]["time"],
                       "end_seconds": group[-1]["time"], "samples": len(group)})
    return visits


def write_image(path: Path, image: np.ndarray) -> None:
    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f"Cannot write {path}")
