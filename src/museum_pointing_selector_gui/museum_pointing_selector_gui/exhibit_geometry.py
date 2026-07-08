from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple


@dataclass(frozen=True)
class ExhibitBox:
    center_x: float
    center_y: float
    width: float
    height: float
    yaw: float = 0.0


def _finite_float(value: Any) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return number


def exhibit_box_from_metadata(metadata: Any) -> Optional[ExhibitBox]:
    if not isinstance(metadata, dict):
        return None
    raw = metadata.get("exhibit_box")
    if not isinstance(raw, dict):
        return None
    center_x = _finite_float(raw.get("center_x"))
    center_y = _finite_float(raw.get("center_y"))
    width = _finite_float(raw.get("width"))
    height = _finite_float(raw.get("height"))
    yaw = _finite_float(raw.get("yaw"))
    if None in (center_x, center_y, width, height, yaw):
        return None
    if width <= 0.0 or height <= 0.0:
        return None
    return ExhibitBox(
        center_x=center_x,
        center_y=center_y,
        width=width,
        height=height,
        yaw=yaw,
    )


def axis_aligned_box_from_bounds(
    x_min: float,
    y_min: float,
    x_max: float,
    y_max: float,
) -> Optional[ExhibitBox]:
    x_min_f = _finite_float(x_min)
    y_min_f = _finite_float(y_min)
    x_max_f = _finite_float(x_max)
    y_max_f = _finite_float(y_max)
    if None in (x_min_f, y_min_f, x_max_f, y_max_f):
        return None
    width = x_max_f - x_min_f
    height = y_max_f - y_min_f
    if width <= 0.0 or height <= 0.0:
        return None
    return ExhibitBox(
        center_x=(x_min_f + x_max_f) / 2.0,
        center_y=(y_min_f + y_max_f) / 2.0,
        width=width,
        height=height,
        yaw=0.0,
    )


def exhibit_box_to_metadata(box: ExhibitBox) -> Dict[str, float]:
    return {
        "center_x": float(box.center_x),
        "center_y": float(box.center_y),
        "width": float(box.width),
        "height": float(box.height),
        "yaw": float(box.yaw),
    }


def exhibit_position_to_metadata(box: ExhibitBox) -> Dict[str, float]:
    return {
        "x": float(box.center_x),
        "y": float(box.center_y),
    }


def exhibit_box_corners(box: ExhibitBox) -> Tuple[Tuple[float, float], ...]:
    half_w = float(box.width) / 2.0
    half_h = float(box.height) / 2.0
    cos_yaw = math.cos(box.yaw)
    sin_yaw = math.sin(box.yaw)
    corners = []
    for local_x, local_y in (
        (-half_w, -half_h),
        (half_w, -half_h),
        (half_w, half_h),
        (-half_w, half_h),
    ):
        world_x = box.center_x + local_x * cos_yaw - local_y * sin_yaw
        world_y = box.center_y + local_x * sin_yaw + local_y * cos_yaw
        corners.append((world_x, world_y))
    return tuple(corners)


def exhibit_box_to_region(box: ExhibitBox) -> Dict[str, float]:
    corners = exhibit_box_corners(box)
    xs = [corner[0] for corner in corners]
    ys = [corner[1] for corner in corners]
    return {
        "x_min": float(min(xs)),
        "y_min": float(min(ys)),
        "x_max": float(max(xs)),
        "y_max": float(max(ys)),
    }


def translate_exhibit_box(box: ExhibitBox, dx: float, dy: float) -> Optional[ExhibitBox]:
    dx_f = _finite_float(dx)
    dy_f = _finite_float(dy)
    if dx_f is None or dy_f is None:
        return None
    return ExhibitBox(
        center_x=float(box.center_x) + dx_f,
        center_y=float(box.center_y) + dy_f,
        width=float(box.width),
        height=float(box.height),
        yaw=float(box.yaw),
    )


def rotate_exhibit_box_towards(
    box: ExhibitBox,
    world_x: float,
    world_y: float,
) -> Optional[ExhibitBox]:
    target_x = _finite_float(world_x)
    target_y = _finite_float(world_y)
    if target_x is None or target_y is None:
        return None
    dx = target_x - float(box.center_x)
    dy = target_y - float(box.center_y)
    if math.hypot(dx, dy) <= 1e-6:
        yaw = float(box.yaw)
    else:
        yaw = math.atan2(dy, dx)
    return ExhibitBox(
        center_x=float(box.center_x),
        center_y=float(box.center_y),
        width=float(box.width),
        height=float(box.height),
        yaw=yaw,
    )


def point_in_exhibit_box(box: ExhibitBox, world_x: float, world_y: float) -> bool:
    dx = float(world_x) - float(box.center_x)
    dy = float(world_y) - float(box.center_y)
    cos_yaw = math.cos(-float(box.yaw))
    sin_yaw = math.sin(-float(box.yaw))
    local_x = dx * cos_yaw - dy * sin_yaw
    local_y = dx * sin_yaw + dy * cos_yaw
    return (
        abs(local_x) <= float(box.width) / 2.0
        and abs(local_y) <= float(box.height) / 2.0
    )


__all__ = [
    "ExhibitBox",
    "axis_aligned_box_from_bounds",
    "exhibit_box_corners",
    "exhibit_box_from_metadata",
    "exhibit_box_to_metadata",
    "exhibit_box_to_region",
    "exhibit_position_to_metadata",
    "point_in_exhibit_box",
    "rotate_exhibit_box_towards",
    "translate_exhibit_box",
]
