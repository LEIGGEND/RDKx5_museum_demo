from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


Point3D = Tuple[float, float, float]


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class DepthObservation:
    depth_m: float
    confidence: float
    valid_samples: int
    total_samples: int
    spread_m: float


def sample_depth_meters(
    depth_image: Sequence[Sequence[float]],
    x_px: float,
    y_px: float,
    *,
    search_radius: int = 1,
    min_depth_m: float = 0.05,
    max_depth_m: float = 8.0,
) -> Optional[float]:
    observation = sample_depth_observation(
        depth_image,
        x_px,
        y_px,
        search_radius=search_radius,
        min_depth_m=min_depth_m,
        max_depth_m=max_depth_m,
    )
    if observation is None:
        return None
    return observation.depth_m


def sample_depth_observation(
    depth_image: Sequence[Sequence[float]],
    x_px: float,
    y_px: float,
    *,
    search_radius: int = 1,
    min_depth_m: float = 0.05,
    max_depth_m: float = 8.0,
) -> Optional[DepthObservation]:
    if search_radius < 0:
        raise ValueError('search_radius must be >= 0')
    if not depth_image:
        return None

    center_x = int(round(x_px))
    center_y = int(round(y_px))
    candidates: List[Tuple[int, int, int]] = []
    valid_depths: List[Tuple[float, int]] = []
    for dy in range(-search_radius, search_radius + 1):
        for dx in range(-search_radius, search_radius + 1):
            candidates.append((abs(dx) + abs(dy), dx, dy))
    candidates.sort()

    for distance, dx, dy in candidates:
        sample_x = center_x + dx
        sample_y = center_y + dy
        if sample_y < 0 or sample_y >= len(depth_image):
            continue
        row = depth_image[sample_y]
        if sample_x < 0 or sample_x >= len(row):
            continue
        value = row[sample_x]
        if isinstance(value, bool):
            continue
        if not isinstance(value, (int, float)):
            continue
        depth_m = float(value)
        if not math.isfinite(depth_m):
            continue
        if depth_m < min_depth_m or depth_m > max_depth_m:
            continue
        valid_depths.append((depth_m, distance))
    if not valid_depths:
        return None
    sorted_depths = sorted(depth for depth, _ in valid_depths)
    middle = len(sorted_depths) // 2
    if len(sorted_depths) % 2 == 1:
        depth_m = sorted_depths[middle]
    else:
        depth_m = (sorted_depths[middle - 1] + sorted_depths[middle]) / 2.0
    spread_m = sorted_depths[-1] - sorted_depths[0]
    nearest_distance = min(distance for _, distance in valid_depths)
    coverage = len(valid_depths) / max(len(candidates), 1)
    spread_limit = max(0.02, depth_m * 0.08)
    spread_quality = 1.0 - min(1.0, spread_m / spread_limit)
    center_quality = 1.0 - min(1.0, nearest_distance / max(search_radius + 1, 1))
    confidence = (coverage * 0.45) + (spread_quality * 0.40) + (center_quality * 0.15)
    return DepthObservation(
        depth_m=depth_m,
        confidence=max(0.0, min(1.0, confidence)),
        valid_samples=len(valid_depths),
        total_samples=len(candidates),
        spread_m=spread_m,
    )


def deproject_pixel_to_camera_point(
    x_px: float,
    y_px: float,
    depth_m: float,
    intrinsics: CameraIntrinsics,
) -> Point3D:
    if depth_m <= 0.0 or not math.isfinite(depth_m):
        raise ValueError('depth_m must be a positive finite number')
    x_m = (float(x_px) - intrinsics.cx) * depth_m / intrinsics.fx
    y_m = (float(y_px) - intrinsics.cy) * depth_m / intrinsics.fy
    return (x_m, y_m, float(depth_m))


def raw_keypoints_with_depth(
    targets: Any,
    depth_image: Sequence[Sequence[float]],
    intrinsics: CameraIntrinsics,
    *,
    search_radius: int = 1,
    min_depth_m: float = 0.05,
    max_depth_m: float = 8.0,
) -> Dict[str, Point3D]:
    measurements = raw_keypoints_with_depth_details(
        targets,
        depth_image,
        intrinsics,
        search_radius=search_radius,
        min_depth_m=min_depth_m,
        max_depth_m=max_depth_m,
    )
    return {
        key: measurement.point_3d
        for key, measurement in measurements.items()
    }


@dataclass(frozen=True)
class EnrichedKeypoint:
    point_3d: Point3D
    depth_m: float
    depth_confidence: float
    valid_samples: int
    total_samples: int
    spread_m: float


def raw_keypoints_with_depth_details(
    targets: Any,
    depth_image: Sequence[Sequence[float]],
    intrinsics: CameraIntrinsics,
    *,
    search_radius: int = 1,
    min_depth_m: float = 0.05,
    max_depth_m: float = 8.0,
) -> Dict[str, EnrichedKeypoint]:
    raw_keypoints = _collect_raw_keypoints(targets)
    enriched: Dict[str, EnrichedKeypoint] = {}
    for key, value in raw_keypoints.items():
        if len(value) < 2:
            continue
        observation = sample_depth_observation(
            depth_image,
            value[0],
            value[1],
            search_radius=search_radius,
            min_depth_m=min_depth_m,
            max_depth_m=max_depth_m,
        )
        if observation is None:
            continue
        point_3d = deproject_pixel_to_camera_point(
            value[0], value[1], observation.depth_m, intrinsics
        )
        enriched[key] = EnrichedKeypoint(
            point_3d=point_3d,
            depth_m=observation.depth_m,
            depth_confidence=observation.confidence,
            valid_samples=observation.valid_samples,
            total_samples=observation.total_samples,
            spread_m=observation.spread_m,
        )
    return enriched


def _collect_raw_keypoints(targets: Any) -> Dict[str, Tuple[float, ...]]:
    collected: Dict[str, Tuple[float, ...]] = {}
    if targets is None:
        return collected
    if isinstance(targets, Mapping):
        for key, value in targets.items():
            point = _coerce_point_tuple(value)
            if isinstance(key, str) and point is not None:
                collected[key] = point
        return collected
    if isinstance(targets, Sequence) and not isinstance(targets, (str, bytes, bytearray)):
        for entry in targets:
            _collect_sequence_entry(entry, collected)
        return collected
    target_list = getattr(targets, 'targets', None)
    if isinstance(target_list, Sequence):
        for target in target_list:
            points = getattr(target, 'points', None)
            if points is None:
                points = getattr(target, 'keypoints', None)
            if not isinstance(points, Sequence):
                continue
            for point in points:
                point_type = getattr(point, 'type', None)
                point_value = getattr(point, 'point', None)
                point_tuple = _coerce_point_tuple(point_value)
                if isinstance(point_type, str) and point_tuple is not None:
                    collected[point_type] = point_tuple
    return collected


def _collect_sequence_entry(entry: Any, collected: Dict[str, Tuple[float, ...]]) -> None:
    if isinstance(entry, Mapping):
        point_type = entry.get('type')
        point_value = entry.get('point')
        if point_value is None:
            point_value = entry.get('xyz')
        if point_value is None:
            point_value = entry.get('position')
        point_tuple = _coerce_point_tuple(point_value)
        if isinstance(point_type, str) and point_tuple is not None:
            collected[point_type] = point_tuple
        return
    if isinstance(entry, tuple) and len(entry) == 2 and isinstance(entry[0], str):
        point_tuple = _coerce_point_tuple(entry[1])
        if point_tuple is not None:
            collected[entry[0]] = point_tuple


def _coerce_point_tuple(value: Any) -> Optional[Tuple[float, ...]]:
    if isinstance(value, Mapping):
        components = []
        for key in ('x', 'y', 'z'):
            component = value.get(key)
            if component is None:
                break
            if isinstance(component, bool) or not isinstance(component, (int, float)):
                return None
            components.append(float(component))
        return tuple(components) if len(components) >= 2 else None
    if isinstance(value, Sequence) and not isinstance(value, (str, bytes, bytearray)):
        components = []
        for component in value:
            if isinstance(component, bool) or not isinstance(component, (int, float)):
                return None
            components.append(float(component))
        return tuple(components) if len(components) >= 2 else None
    return None
