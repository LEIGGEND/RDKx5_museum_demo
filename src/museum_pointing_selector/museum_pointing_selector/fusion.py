"""Fusion layer for the museum pointing selector (plan task-10).

This module is the **integration glue** between:

  * the upstream TROS ``hand_lmk_detection`` chain publishing
    ``ai_msgs/msg/PerceptionTargets`` on ``/hobot_hand_lmk_detection``
    (joints observation),
  * the v1 shoulder / elbow / wrist pointing-geometry core
    (:mod:`museum_pointing_selector.geometry`), which converts a
    joints dict into a :class:`PointingRayCandidate`, and
  * the semantic-map exhibit annotations produced by
    :mod:`museum_pointing_selector.annotation_loader` (which carries
    each exhibit's ``frame``, ``region`` and/or ``pose``).

The module is intentionally pure-Python: it does **not** import
``rclpy``, ``numpy``, ``cv2`` or ``transforms3d``. All of the following
are handled in standard-library math only:

  * :func:`joints_from_perception_targets` - duck-typed joints
    extraction from a ``PerceptionTargets``-like object (v1 stub).
  * :func:`lift_and_resolve` - resolve a (map-frame) pointing ray
    against an :class:`ExhibitAnnotation` set, frame-aware, with
    explicit no-result behaviour for missing depth.

Frame model
-----------

The geometry core returns a :class:`PointingRayCandidate` in the
**same frame as the joints** it was fed (the upstream detector frame,
typically ``camera_link``). The actual ``map -> camera_link`` TF lookup
is owned by plan task-9; this fusion module **consumes the lifted
ray** (i.e. the ray is expected to already be expressed in
``map_frame`` when it reaches :func:`lift_and_resolve`). That is the
"fusion just consumes the lifted ray" contract documented in the plan.

Because the ray itself does not carry a frame field, the frame
assertion in :func:`lift_and_resolve` is enforced at the exhibit
side: every :class:`ExhibitAnnotation` declares its own ``frame``, and
the function only considers exhibits whose ``frame`` matches the
caller-supplied ``map_frame``. Exhibits in other frames are silently
ignored (this is the "filter to the requested frame" behaviour the
plan calls out as the "frame-aware" assertion).

Missing-depth contract
----------------------

When the upstream depth sampler cannot produce a usable 3D point at
the hand/wrist pixel (e.g. NaN depth, zero disparity, out-of-range),
the joints dict that reaches the geometry core is empty or only
partially populated. The geometry core then drops to the
``"insufficient"`` rule and returns a rejected
:class:`PointingRayCandidate` (``confidence == 0.0``,
``fallback_used == "insufficient"``). :func:`lift_and_resolve`
short-circuits on a rejected candidate and returns ``None``, which is
the "no-result" path the plan mandates. **No exhibit is fabricated**
when depth is missing.

Pose-only exhibits
------------------

Some annotations only declare a ``pose`` (x, y, yaw) and no ``region``.
For those, :func:`lift_and_resolve` uses a 2D ray-point test: the ray
hits the exhibit when its closest approach in the map's x/y plane
comes within :data:`DEFAULT_POSE_HIT_RADIUS` of the pose. The
threshold is intentionally conservative for v1 (it is much smaller
than the typical inter-exhibit spacing in the museum map, so two
exhibits do not overlap under the point-hit model).

Usage
-----

    >>> from museum_pointing_selector.fusion import (
    ...     lift_and_resolve, joints_from_perception_targets,
    ... )
    >>> from museum_pointing_selector.geometry import compute_pointing_ray
    >>> from museum_pointing_selector.annotation_loader import load_annotations
    >>>
    >>> joints = joints_from_perception_targets({
    ...     "left_shoulder": (0.0, 0.0, 0.0),
    ...     "left_elbow":    (0.20, 0.0, 0.10),
    ...     "left_wrist":    (0.40, 0.0, 0.20),
    ... })
    >>> ray = compute_pointing_ray(joints)            # in camera_link
    >>> # ... TF lift into 'map' is owned by task-9 ...
    >>> exhibits = load_annotations("/path/to/semantic_map.yaml")
    >>> candidate = lift_and_resolve(ray, exhibits)    # None or ResolvedCandidate
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import (
    Any,
    Dict,
    List,
    Mapping,
    Optional,
    Sequence,
    Tuple,
)

from .annotation_loader import ExhibitAnnotation
from .geometry import PointingRayCandidate


# A 3D point is represented as a 3-tuple of finite floats. The same
# convention is used by :mod:`museum_pointing_selector.geometry`.
Point3D = Tuple[float, float, float]


# Default map frame. The plan commits to resolving the pointing ray
# in the ``map`` frame produced by the operator-authored semantic
# map. Callers can override this only when a non-standard map frame
# has been declared in ``semantic_map.schema.yaml``.
DEFAULT_MAP_FRAME: str = "map"

# Default half-extent (in metres) for treating a pose-only exhibit as
# "hit" by the pointing ray. The default is intentionally smaller
# than the typical inter-exhibit spacing in the museum map (the
# closest pair of exhibits in ``config/semantic_map.yaml`` is more
# than 2 m apart), so a pose-only hit never bleeds into a neighbour.
DEFAULT_POSE_HIT_RADIUS: float = 0.5
DEFAULT_NEAR_MISS_MARGIN: float = 0.35

# Numeric guard: components whose magnitude is below this threshold
# are treated as zero in the slab method. Matches the geometry core's
# degenerate-direction guard.
_DENOM_EPS: float = 1e-9


# ---------------------------------------------------------------------------
# Public dataclass
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class PreparedExhibitAnnotation:
    exhibit_id: str
    region_bounds: Optional[Tuple[float, float, float, float]] = None
    pose_xy: Optional[Tuple[float, float]] = None
    target_xy: Optional[Tuple[float, float]] = None


@dataclass(frozen=True)
class ResolvedCandidate:
    """A successful ray-to-exhibit resolution.

    Attributes
    ----------
    exhibit_id:
        The ``id`` of the exhibit that owns the hit region/pose.
    confidence:
        The geometry-core confidence carried over from the
        :class:`PointingRayCandidate` that produced the hit. This is
        a value in ``[0.0, 1.0]``. Callers that need a fused
        "ray quality x annotation quality" score should multiply by
        any exhibit-side confidence they compute separately.
    ray_distance:
        The non-negative parametric distance along the ray (in
        metres, using the ray's *unit-length* direction) at which the
        closest approach to the exhibit occurs. ``0.0`` when the ray
        origin is inside the exhibit's region.
    frame_id:
        The frame the ray is expressed in. Always equal to the
        ``map_frame`` argument of :func:`lift_and_resolve`. Carried
        on the dataclass so downstream consumers (debug topic,
        stability gate) do not have to track it separately.
    ray_origin_3d, ray_direction_3d:
        The 3D ray that produced the hit, in ``frame_id``. The
        direction is unit length; ``ray_distance`` is the scalar such
        that ``origin + distance * direction`` is the entry point
        (for region hits) or the closest-approach point (for pose
        hits).
    """

    exhibit_id: str
    confidence: float
    ray_distance: float
    frame_id: str
    ray_origin_3d: Point3D
    ray_direction_3d: Point3D

    def __init__(
        self,
        exhibit_id: str,
        confidence: float,
        ray_distance: float,
        frame_id: str,
        ray_origin_3d: Point3D,
        ray_direction_3d: Point3D,
    ) -> None:
        # Use object.__setattr__ because the dataclass is frozen.
        if not isinstance(exhibit_id, str) or not exhibit_id:
            raise ValueError(
                f"exhibit_id must be a non-empty string, got {exhibit_id!r}"
            )
        if not isinstance(frame_id, str) or not frame_id:
            raise ValueError(
                f"frame_id must be a non-empty string, got {frame_id!r}"
            )
        if not math.isfinite(float(confidence)):
            raise ValueError(
                f"confidence must be a finite number, got {confidence!r}"
            )
        if not math.isfinite(float(ray_distance)) or float(ray_distance) < 0.0:
            raise ValueError(
                f"ray_distance must be a non-negative finite number, got "
                f"{ray_distance!r}"
            )
        object.__setattr__(self, "exhibit_id", exhibit_id)
        object.__setattr__(self, "confidence", float(confidence))
        object.__setattr__(self, "ray_distance", float(ray_distance))
        object.__setattr__(self, "frame_id", frame_id)
        object.__setattr__(self, "ray_origin_3d", tuple(ray_origin_3d))
        object.__setattr__(self, "ray_direction_3d", tuple(ray_direction_3d))


@dataclass(frozen=True)
class RankedExhibitCandidate:
    exhibit_id: str
    score: float
    ray_distance: float
    lateral_distance: float
    alignment: float
    hit_type: str


@dataclass(frozen=True)
class RankedRaySelection:
    primary: RankedExhibitCandidate
    candidates: Tuple[RankedExhibitCandidate, ...]
    margin: float


# ---------------------------------------------------------------------------
# joints_from_perception_targets
# ---------------------------------------------------------------------------


# Mapping from the four canonical v1 joint names to the keypoint
# aliases the TROS ``hand_lmk_detection`` / body-detection chain may
# emit. The aliases are tried in declaration order; the first one
# that is present in the input wins. ``left_*`` and ``right_*``
# variants are kept symmetric so a one-arm visitor is handled the
# same as a two-arm visitor.
_JOINT_KEY_ALIASES: Mapping[str, Tuple[str, ...]] = {
    "shoulder": ("left_shoulder", "right_shoulder", "shoulder"),
    "elbow": ("left_elbow", "right_elbow", "elbow"),
    "wrist": ("left_wrist", "right_wrist", "wrist"),
    "hand": ("left_hand", "right_hand", "hand", "hand_landmark"),
}

_OPTIONAL_JOINT_KEY_ALIASES: Mapping[str, Tuple[str, ...]] = {
    "index_mcp": ("left_index_mcp", "right_index_mcp", "index_mcp"),
    "index_pip": ("left_index_pip", "right_index_pip", "index_pip"),
    "index_tip": ("left_index_tip", "right_index_tip", "index_tip", "index_fingertip"),
}


def joints_from_perception_targets(
    targets: Any,
    frame_id: str = "camera_link",
) -> Dict[str, object]:
    """Extract a ``{shoulder, elbow, wrist, hand}`` mapping from upstream input.

    Parameters
    ----------
    targets:
        A duck-typed ``PerceptionTargets``-like object, a list of
        keypoint dicts, or a plain ``dict`` of keypoint-name ->
        3-element coordinate. Three input shapes are supported:

        1. **Mapping** (``dict``) of keypoint name to 3-element
           coordinate. This is the **deterministic joints fixture**
           the plan calls out for offline / unit tests.
        2. **Sequence** of keypoint entries. Each entry may be a
           ``dict`` with ``"type"`` and ``"point"`` keys (the
           ``ai_msgs/msg/Point`` shape) or a 2-tuple ``(name, xyz)``.
        3. **Duck-typed object** with a ``.targets`` attribute whose
           items expose ``.points`` (or ``.keypoints``). This is the
           live ``PerceptionTargets`` shape; the helper never imports
           the TROS message types, so the call site can pass either
           a real ROS message or a hand-built mock.

        Missing / malformed entries are silently dropped (the geometry
        core treats absent joints as "not available").
    frame_id:
        The frame the returned joints are expressed in. Recorded as
        metadata only; the geometry core does not consume it. The
        default ``"camera_link"`` matches the ``camera_frame``
        parameter declared in ``museum_pointing_selector_node.py``.

    Returns
    -------
    dict
        A plain ``dict`` with exactly the keys ``"shoulder"``,
        ``"elbow"``, ``"wrist"`` and ``"hand"``. Each value is a
        ``(x, y, z)`` 3-tuple of finite floats, or ``None`` when no
        alias of that joint is present in the input. The dict is
        directly consumable by
        :func:`museum_pointing_selector.geometry.compute_pointing_ray`
        (the geometry core only inspects the four canonical keys and
        ignores extras).

    Notes
    -----
    This is a v1 **stub-by-design**: the upstream ``hand_lmk_detection``
    chain will, in production, produce a real
    ``ai_msgs/msg/PerceptionTargets`` whose ``targets`` list carries
    per-person ROIs with ``points`` carrying TROS keypoint type
    strings. The plan explicitly allows the v1 integration to be
    driven by a deterministic joints fixture for offline tests, which
    is why the helper accepts a plain dict.

    The helper never imports ``rclpy`` or any TROS message module, so
    the same code path is exercised by unit tests, the integration
    harness, and the ROS node.
    """
    raw_joints: Dict[str, Point3D] = {}
    _collect_joints(targets, raw_joints)

    joints: Dict[str, object] = {
        "shoulder": None,
        "elbow": None,
        "wrist": None,
        "hand": None,
    }

    preferred_side = _preferred_side(raw_joints)
    if preferred_side is not None:
        for canonical in ("shoulder", "elbow", "wrist", "hand"):
            preferred_alias = f"{preferred_side}_{canonical}"
            if preferred_alias in raw_joints:
                joints[canonical] = raw_joints[preferred_alias]

    for canonical, aliases in _JOINT_KEY_ALIASES.items():
        if joints[canonical] is not None:
            continue
        for alias in aliases:
            if alias in raw_joints:
                joints[canonical] = raw_joints[alias]
                break

    for canonical, aliases in _OPTIONAL_JOINT_KEY_ALIASES.items():
        selected: Optional[Point3D] = None
        if preferred_side is not None:
            preferred_alias = f"{preferred_side}_{canonical}"
            selected = raw_joints.get(preferred_alias)
        if selected is None:
            for alias in aliases:
                if alias in raw_joints:
                    selected = raw_joints[alias]
                    break
        if selected is not None:
            joints[canonical] = selected

    # ``frame_id`` is metadata the rest of the pipeline can read but
    # the geometry core will not consume. We stash it on the dict
    # under a non-canonical key so it survives round-trips through
    # the joints pipeline without colliding with the four joint keys
    # the geometry core looks up. The leading underscore matches the
    # Python convention of "internal, but exported for callers that
    # care about provenance".
    joints["_frame_id"] = frame_id  # type: ignore[assignment]
    return joints


# ---------------------------------------------------------------------------
# lift_and_resolve
# ---------------------------------------------------------------------------


def lift_and_resolve(
    ray: PointingRayCandidate,
    exhibits: Sequence[ExhibitAnnotation],
    *,
    map_frame: str = DEFAULT_MAP_FRAME,
    pose_hit_radius: float = DEFAULT_POSE_HIT_RADIUS,
) -> Optional[ResolvedCandidate]:
    """Resolve a map-space pointing ray against exhibit annotations.

    Parameters
    ----------
    ray:
        The pointing-ray candidate produced by the geometry core
        (:func:`museum_pointing_selector.geometry.compute_pointing_ray`).
        The ray is expected to be **already expressed in
        ``map_frame``**; the actual TF lookup is owned by plan
        task-9. The geometry core's output is
        ``is_accepted == False`` when the upstream joints could not
        form a valid ray (the "missing depth" or "no joints" case);
        this function short-circuits on a rejected ray and returns
        ``None`` instead of fabricating a hit.
    exhibits:
        The exhibit annotations produced by
        :func:`museum_pointing_selector.annotation_loader.load_annotations`.
        Each annotation declares its own ``frame``; only annotations
        whose ``frame`` matches ``map_frame`` are considered. This
        is the "frame-aware" assertion the plan mandates.
    map_frame:
        The frame the ray is expressed in and the frame the
        resolver expects exhibits to be declared in. Defaults to
        ``"map"`` (the museum semantic-map frame).
    pose_hit_radius:
        Half-extent in metres used to treat a pose-only exhibit as
        "hit" by the pointing ray. Has no effect on region-style
        exhibits. Defaults to :data:`DEFAULT_POSE_HIT_RADIUS`.

    Returns
    -------
    ResolvedCandidate or None
        The exhibit whose region (or pose, within ``pose_hit_radius``)
        contains the closest forward-facing intersection of the
        pointing ray. Returns ``None`` when:

        * the ray was rejected by the geometry core (missing
          depth / no joints / insufficient geometry),
        * the exhibits list is empty,
        * no exhibit is declared in ``map_frame``, or
        * the ray does not intersect any exhibit's region/pose.

        "Closest hit" tie-break: the exhibit with the smallest
        non-negative parametric distance ``t`` along the ray wins.
    """
    if not isinstance(ray, PointingRayCandidate):
        raise TypeError(
            f"ray must be a PointingRayCandidate, got {type(ray).__name__}"
        )
    if exhibits is None:
        return None

    # ---- Missing-depth / insufficient geometry short-circuit ----
    # The geometry core already encodes the "no usable joints" case
    # as ``is_accepted == False`` (confidence 0.0, fallback_used
    # "insufficient"). We trust that contract: a rejected ray is
    # always a no-result, regardless of how nice the exhibits look.
    if not ray.is_accepted:
        return None
    if (
        ray.origin_3d is None
        or ray.direction_3d is None
        or not _is_unit_length(ray.direction_3d)
    ):
        return None

    prepared_exhibits = prepare_annotations(exhibits, map_frame=map_frame)
    return resolve_prepared_ray(
        ray,
        prepared_exhibits,
        map_frame=map_frame,
        pose_hit_radius=pose_hit_radius,
    )


def prepare_annotations(
    exhibits: Sequence[ExhibitAnnotation],
    *,
    map_frame: str = DEFAULT_MAP_FRAME,
) -> Tuple[PreparedExhibitAnnotation, ...]:
    if not exhibits:
        return ()
    prepared: List[PreparedExhibitAnnotation] = []
    for exhibit in exhibits:
        if getattr(exhibit, 'frame', None) != map_frame:
            continue
        region = getattr(exhibit, 'region', None)
        if region is not None:
            target_xy = ((region.x_min + region.x_max) / 2.0, (region.y_min + region.y_max) / 2.0)
            prepared.append(
                PreparedExhibitAnnotation(
                    exhibit_id=exhibit.id,
                    region_bounds=(
                        region.x_min,
                        region.y_min,
                        region.x_max,
                        region.y_max,
                    ),
                    target_xy=target_xy,
                )
            )
            continue
        pose = getattr(exhibit, 'pose', None)
        if pose is not None:
            prepared.append(
                PreparedExhibitAnnotation(
                    exhibit_id=exhibit.id,
                    pose_xy=(pose.x, pose.y),
                    target_xy=(pose.x, pose.y),
                )
            )
    return tuple(prepared)


def rank_prepared_ray(
    ray: PointingRayCandidate,
    exhibits: Sequence[PreparedExhibitAnnotation],
    *,
    map_frame: str = DEFAULT_MAP_FRAME,
    pose_hit_radius: float = DEFAULT_POSE_HIT_RADIUS,
    near_miss_margin: float = DEFAULT_NEAR_MISS_MARGIN,
    top_k: int = 3,
) -> Tuple[RankedExhibitCandidate, ...]:
    if not exhibits:
        return ()
    if not ray.is_accepted or ray.origin_3d is None or ray.direction_3d is None:
        return ()
    origin_2d = (ray.origin_3d[0], ray.origin_3d[1])
    direction_2d = (ray.direction_3d[0], ray.direction_3d[1])
    ranked: List[RankedExhibitCandidate] = []
    for exhibit in exhibits:
        candidate = _rank_prepared_exhibit(
            origin_2d,
            direction_2d,
            exhibit,
            ray.confidence,
            pose_hit_radius=pose_hit_radius,
            near_miss_margin=near_miss_margin,
        )
        if candidate is None:
            continue
        ranked.append(candidate)
    ranked.sort(key=lambda item: (-item.score, item.ray_distance, item.lateral_distance, item.exhibit_id))
    if top_k <= 0:
        return tuple(ranked)
    return tuple(ranked[:top_k])


def select_prepared_ray(
    ray: PointingRayCandidate,
    exhibits: Sequence[PreparedExhibitAnnotation],
    *,
    map_frame: str = DEFAULT_MAP_FRAME,
    pose_hit_radius: float = DEFAULT_POSE_HIT_RADIUS,
    near_miss_margin: float = DEFAULT_NEAR_MISS_MARGIN,
    top_k: int = 3,
) -> Optional[RankedRaySelection]:
    ranked = rank_prepared_ray(
        ray,
        exhibits,
        map_frame=map_frame,
        pose_hit_radius=pose_hit_radius,
        near_miss_margin=near_miss_margin,
        top_k=top_k,
    )
    if not ranked:
        return None
    primary = ranked[0]
    margin = primary.score
    if len(ranked) > 1:
        margin = max(0.0, primary.score - ranked[1].score)
    return RankedRaySelection(primary=primary, candidates=ranked, margin=margin)


def resolve_prepared_ray(
    ray: PointingRayCandidate,
    exhibits: Sequence[PreparedExhibitAnnotation],
    *,
    map_frame: str = DEFAULT_MAP_FRAME,
    pose_hit_radius: float = DEFAULT_POSE_HIT_RADIUS,
) -> Optional[ResolvedCandidate]:
    if not exhibits:
        return None
    if ray.origin_3d is None or ray.direction_3d is None:
        return None

    # ---- Closest-hit resolution in the (x, y) plane ----
    # Exhibits are 2D in the loader (x, y in the map frame), so the
    # 3D ray is intersected against each exhibit's x/y footprint.
    # The z component is carried on the result for downstream
    # consumers but is not used by the intersection itself.
    origin_2d = (ray.origin_3d[0], ray.origin_3d[1])
    direction_2d = (ray.direction_3d[0], ray.direction_3d[1])

    best: Optional[Tuple[float, PreparedExhibitAnnotation]] = None
    for ex in exhibits:
        t = _ray_prepared_exhibit_intersect_2d(
            origin_2d,
            direction_2d,
            ex,
            pose_hit_radius,
        )
        if t is None:
            continue
        if best is None or t < best[0]:
            best = (t, ex)

    if best is None:
        return None
    t_hit, exhibit = best

    return ResolvedCandidate(
        exhibit_id=exhibit.exhibit_id,
        confidence=ray.confidence,
        ray_distance=t_hit,
        frame_id=map_frame,
        ray_origin_3d=ray.origin_3d,
        ray_direction_3d=ray.direction_3d,
    )


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


def _collect_joints(targets: Any, out: Dict[str, Point3D]) -> None:
    """Populate ``out`` with keypoint name -> ``Point3D`` from any input shape.

    Three input shapes are handled (see
    :func:`joints_from_perception_targets` for the full description).
    The function mutates ``out`` in place; later aliases never
    overwrite earlier ones (matches the "first alias wins" rule used
    for the four canonical joints).
    """
    if targets is None:
        return

    # Path 1: plain Mapping (the deterministic joints fixture).
    if isinstance(targets, Mapping):
        for key, value in targets.items():
            if not isinstance(key, str):
                continue
            if key.startswith("_"):
                # Skip metadata keys (e.g. _frame_id) that may have
                # been added on a round-trip.
                continue
            pt = _coerce_xyz(value)
            if pt is not None and key not in out:
                out[key] = pt
        return

    # Path 2: Sequence of keypoint entries.
    if isinstance(targets, (list, tuple)):
        for entry in targets:
            if isinstance(entry, Mapping):
                name = entry.get("type")
                point = (
                    entry.get("point")
                    or entry.get("xyz")
                    or entry.get("position")
                )
            elif isinstance(entry, (list, tuple)) and len(entry) == 2:
                name, point = entry
            else:
                continue
            if not isinstance(name, str):
                continue
            pt = _coerce_xyz(point)
            if pt is not None and name not in out:
                out[name] = pt
        return

    # Path 3: duck-typed PerceptionTargets.
    sub_targets = getattr(targets, "targets", None)
    if isinstance(sub_targets, (list, tuple)):
        for roi in sub_targets:
            points = getattr(roi, "points", None)
            if points is None:
                points = getattr(roi, "keypoints", None)
            if not isinstance(points, (list, tuple)):
                continue
            for p in points:
                ptype = getattr(p, "type", None)
                ppoint = getattr(p, "point", None)
                if ptype is None and isinstance(p, Mapping):
                    ptype = p.get("type")
                if ppoint is None and isinstance(p, Mapping):
                    ppoint = (
                        p.get("point")
                        or p.get("xyz")
                        or p.get("position")
                    )
                if not isinstance(ptype, str):
                    continue
                pt = _coerce_xyz(ppoint)
                if pt is not None and ptype not in out:
                    out[ptype] = pt


def _preferred_side(raw_joints: Mapping[str, Point3D]) -> Optional[str]:
    left_score = _side_score('left', raw_joints)
    right_score = _side_score('right', raw_joints)
    if left_score <= 0.0 and right_score <= 0.0:
        return None
    if right_score > left_score:
        return 'right'
    if left_score > right_score:
        return 'left'
    return None


def _side_score(side: str, raw_joints: Mapping[str, Point3D]) -> float:
    shoulder = raw_joints.get(f'{side}_shoulder')
    elbow = raw_joints.get(f'{side}_elbow')
    wrist = raw_joints.get(f'{side}_wrist')
    hand = raw_joints.get(f'{side}_hand')
    score = 0.0
    for point in (shoulder, elbow, wrist, hand):
        if point is not None:
            score += 10.0
    if shoulder is not None and hand is not None:
        score += _distance(shoulder, hand)
    elif shoulder is not None and wrist is not None:
        score += _distance(shoulder, wrist)
    elif elbow is not None and wrist is not None:
        score += _distance(elbow, wrist)
    return score


def _distance(a: Point3D, b: Point3D) -> float:
    return math.sqrt(
        (a[0] - b[0]) ** 2 +
        (a[1] - b[1]) ** 2 +
        (a[2] - b[2]) ** 2
    )


def _coerce_xyz(value: Any) -> Optional[Point3D]:
    """Return ``value`` as a 3-tuple of finite floats, or ``None``.

    Mirrors the geometry core's ``_coerce_point3d`` helper: rejects
    ``None``, wrong-length iterables, non-numeric entries, ``bool``,
    and ``NaN``/``inf``. Returning ``None`` (rather than raising)
    keeps the joints-extraction path tolerant of partial detections.
    """
    if value is None:
        return None
    try:
        iterator = iter(value)  # type: ignore[arg-type]
    except TypeError:
        return None
    coords: List[float] = []
    for component in iterator:
        if isinstance(component, bool):
            return None
        try:
            f = float(component)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(f):
            return None
        coords.append(f)
    if len(coords) != 3:
        return None
    return (coords[0], coords[1], coords[2])


def _is_unit_length(direction: Point3D, tol: float = 1e-6) -> bool:
    """Return True iff ``direction`` is unit length to ``tol``."""
    norm = math.sqrt(sum(c * c for c in direction))
    return math.isfinite(norm) and abs(norm - 1.0) <= tol


def _ray_aabb_2d(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    x_min: float,
    y_min: float,
    x_max: float,
    y_max: float,
) -> Optional[float]:
    """2D ray-axis-aligned-bounding-box intersection (slab method).

    Returns the parametric distance ``t >= 0`` along the ray at which
    the ray enters the box, or ``None`` if the ray misses the box,
    starts inside it, or the box is entirely behind the ray origin.
    The z component of the 3D ray is ignored: the resolver operates
    on the (x, y) plane of the map frame.
    """
    ox, oy = origin_2d
    dx, dy = direction_2d
    if x_min <= ox <= x_max and y_min <= oy <= y_max:
        return None
    t_min = 0.0
    t_max = math.inf

    # X slab.
    if abs(dx) < _DENOM_EPS:
        # Ray is parallel to the x-slab. Miss iff the origin is
        # outside the slab.
        if ox < x_min or ox > x_max:
            return None
    else:
        t1 = (x_min - ox) / dx
        t2 = (x_max - ox) / dx
        if t1 > t2:
            t1, t2 = t2, t1
        t_min = max(t_min, t1)
        t_max = min(t_max, t2)
        if t_min > t_max:
            return None

    # Y slab.
    if abs(dy) < _DENOM_EPS:
        if oy < y_min or oy > y_max:
            return None
    else:
        t1 = (y_min - oy) / dy
        t2 = (y_max - oy) / dy
        if t1 > t2:
            t1, t2 = t2, t1
        t_min = max(t_min, t1)
        t_max = min(t_max, t2)
        if t_min > t_max:
            return None

    # The box is entirely behind the ray origin.
    if t_max < 0.0:
        return None
    return t_min


def _ray_point_2d(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    px: float,
    py: float,
    radius: float,
) -> Optional[float]:
    """2D ray-point hit test for pose-only exhibits.

    Returns the parametric distance along the ray to the closest
    approach of the ray to ``(px, py)`` when that closest approach
    is within ``radius`` and in front of the ray origin. Returns
    ``None`` otherwise.
    """
    ox, oy = origin_2d
    dx, dy = direction_2d
    rx = px - ox
    ry = py - oy
    t_closest = rx * dx + ry * dy  # projection onto unit direction
    if t_closest < 0.0:
        return None  # closest approach is behind the ray origin
    closest_x = ox + t_closest * dx
    closest_y = oy + t_closest * dy
    d2 = (closest_x - px) ** 2 + (closest_y - py) ** 2
    if d2 > radius * radius:
        return None
    return t_closest


def _ray_exhibit_intersect_2d(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    exhibit: ExhibitAnnotation,
    pose_hit_radius: float,
) -> Optional[float]:
    """Find the parametric distance ``t`` to the first hit on ``exhibit``.

    Prefers the exhibit's ``region`` (if any). Falls back to the
    pose's point-hit model for pose-only exhibits. Returns ``None``
    if the exhibit has neither a region nor a pose (the validator
    guarantees at least one is set, so this branch is defensive).
    """
    region = getattr(exhibit, "region", None)
    if region is not None:
        return _ray_aabb_2d(
            origin_2d,
            direction_2d,
            region.x_min,
            region.y_min,
            region.x_max,
            region.y_max,
        )
    pose = getattr(exhibit, "pose", None)
    if pose is not None:
        return _ray_point_2d(
            origin_2d, direction_2d, pose.x, pose.y, pose_hit_radius
        )
    return None


def _ray_prepared_exhibit_intersect_2d(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    exhibit: PreparedExhibitAnnotation,
    pose_hit_radius: float,
) -> Optional[float]:
    if exhibit.region_bounds is not None:
        x_min, y_min, x_max, y_max = exhibit.region_bounds
        return _ray_aabb_2d(
            origin_2d,
            direction_2d,
            x_min,
            y_min,
            x_max,
            y_max,
        )
    if exhibit.pose_xy is not None:
        pose_x, pose_y = exhibit.pose_xy
        return _ray_point_2d(
            origin_2d,
            direction_2d,
            pose_x,
            pose_y,
            pose_hit_radius,
        )
    return None


def _rank_prepared_exhibit(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    exhibit: PreparedExhibitAnnotation,
    ray_confidence: float,
    *,
    pose_hit_radius: float,
    near_miss_margin: float,
) -> Optional[RankedExhibitCandidate]:
    target_xy = exhibit.target_xy
    if target_xy is None:
        return None
    hit_t = _ray_prepared_exhibit_intersect_2d(
        origin_2d,
        direction_2d,
        exhibit,
        pose_hit_radius,
    )
    near_miss_radius = _prepared_exhibit_near_miss_radius(exhibit, pose_hit_radius, near_miss_margin)
    closest_t, lateral_distance = _ray_point_distance_2d(
        origin_2d,
        direction_2d,
        target_xy[0],
        target_xy[1],
    )
    if hit_t is None and (closest_t is None or lateral_distance is None or lateral_distance > near_miss_radius):
        return None
    ray_distance = hit_t if hit_t is not None else closest_t
    if ray_distance is None:
        return None
    lateral_value = 0.0 if hit_t is not None else float(lateral_distance or 0.0)
    hit_type = 'region_hit' if hit_t is not None and exhibit.region_bounds is not None else 'pose_hit'
    if hit_t is None:
        hit_type = 'near_miss'
    alignment = _alignment_to_target(origin_2d, direction_2d, target_xy)
    distance_quality = 1.0 - min(1.0, ray_distance / 8.0)
    lateral_quality = 1.0 - min(1.0, lateral_value / max(near_miss_radius, _DENOM_EPS))
    region_bonus = 0.15 if hit_t is not None else 0.0
    score = (
        float(ray_confidence) * 0.35
        + alignment * 0.20
        + distance_quality * 0.20
        + lateral_quality * 0.20
        + region_bonus * (1.0 / 3.0)
    )
    score = max(0.0, min(1.0, score))
    return RankedExhibitCandidate(
        exhibit_id=exhibit.exhibit_id,
        score=score,
        ray_distance=float(ray_distance),
        lateral_distance=lateral_value,
        alignment=alignment,
        hit_type=hit_type,
    )


def _prepared_exhibit_near_miss_radius(
    exhibit: PreparedExhibitAnnotation,
    pose_hit_radius: float,
    near_miss_margin: float,
) -> float:
    if exhibit.region_bounds is not None:
        x_min, y_min, x_max, y_max = exhibit.region_bounds
        width = max(0.0, x_max - x_min)
        height = max(0.0, y_max - y_min)
        half_diagonal = math.sqrt(width * width + height * height) / 2.0
        return max(pose_hit_radius, half_diagonal + near_miss_margin)
    return max(pose_hit_radius, pose_hit_radius + near_miss_margin)


def _ray_point_distance_2d(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    px: float,
    py: float,
) -> Tuple[Optional[float], Optional[float]]:
    ox, oy = origin_2d
    dx, dy = direction_2d
    rx = px - ox
    ry = py - oy
    t_closest = rx * dx + ry * dy
    if t_closest < 0.0:
        return None, None
    closest_x = ox + t_closest * dx
    closest_y = oy + t_closest * dy
    lateral_distance = math.sqrt((closest_x - px) ** 2 + (closest_y - py) ** 2)
    return t_closest, lateral_distance


def _alignment_to_target(
    origin_2d: Tuple[float, float],
    direction_2d: Tuple[float, float],
    target_xy: Tuple[float, float],
) -> float:
    tx = target_xy[0] - origin_2d[0]
    ty = target_xy[1] - origin_2d[1]
    target_norm = math.sqrt(tx * tx + ty * ty)
    if target_norm < _DENOM_EPS:
        return 1.0
    alignment = ((tx / target_norm) * direction_2d[0]) + ((ty / target_norm) * direction_2d[1])
    return max(0.0, min(1.0, alignment))


__all__ = [
    "DEFAULT_MAP_FRAME",
    "DEFAULT_POSE_HIT_RADIUS",
    "Point3D",
    "PreparedExhibitAnnotation",
    "RankedExhibitCandidate",
    "RankedRaySelection",
    "ResolvedCandidate",
    "joints_from_perception_targets",
    "lift_and_resolve",
    "prepare_annotations",
    "rank_prepared_ray",
    "resolve_prepared_ray",
    "select_prepared_ray",
]
