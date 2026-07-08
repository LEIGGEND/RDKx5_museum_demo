"""Shoulder / elbow / wrist pointing geometry core (v1).

This module is the geometric core of the museum pointing selector. It takes a
mapping of upper-body joint observations and converts them into a pointing
ray candidate (an origin 3D point and a unit 3D direction) with a
confidence score and a free-form ``fallback_used`` string.

The module is **deliberately pure**:

* it does not import ``rclpy``, ``numpy``, ``transforms3d``, ``opencv`` or
  any other third-party library;
* it does not perform any TF / camera-to-map transforms;
* it does not know about exhibits, semantic maps, or ``/sign``.

All joints are expected to be 3D points expressed in the **same** frame
(e.g. ``camera_link``). The conversion into map space, the stereo depth
sampling, and the resolution against the semantic map are the
responsibility of the higher-level integration task (plan task-10).

v1 shoulder / elbow / wrist fused axis
--------------------------------------

The primary v1 direction is the *fused arm axis*:

    d = normalize( (E - S) + (W - E) ) / 2
      = normalize(W - S)

i.e. the normalized average of the ``shoulder -> elbow`` and
``elbow -> wrist`` segments. This is the same as the normalized
``shoulder -> wrist`` vector when the three joints are perfectly
collinear, but it stays well defined even when the elbow is bent or
its measurement is noisy: in that case the average is taken to be the
best linear approximation of the overall arm direction.

When a ``hand`` cue is available, it is used as a *refinement* of the
origin only (the hand sits closer to the actual pointing tip than the
wrist). The direction remains the fused SEW axis; fingertip-only
targeting is **never** used as a primary mode.

Fallback ladder (priority order)
--------------------------------

The selector goes down this list and returns the first rule that
applies. Earlier rules win, so missing-joint configurations are
explicitly and deterministically handled:

    1. shoulder, elbow, wrist, hand    -> confidence 0.95  (SEW + hand)
    2. shoulder, elbow, wrist          -> confidence 0.90  (SEW only)
    3. elbow, wrist                    -> confidence 0.60  (fallback_used="elbow_wrist")
    4. shoulder, wrist                 -> confidence 0.60  (fallback_used="shoulder_wrist")
    5. anything else                   -> confidence 0.00  (fallback_used="insufficient")

Rule 5 explicitly covers the "EW declared but wrist missing",
"fingertip-only" and "no joints at all" cases: the ray is rejected
and the returned ``PointingRayCandidate`` has ``confidence == 0.0``,
``origin_3d is None`` and ``direction_3d is None``.

Robustness contract
-------------------

* Any joint that is missing, ``None``, wrong-length, contains ``NaN``
  / ``inf``, or contains a non-numeric value is treated as
  *unavailable* and falls into the fallback ladder.
* Degenerate directions (zero-norm, near-zero) are treated as
  "unusable joints" and also drop into the fallback ladder.
* The function is deterministic and has no side effects: the same
  input always produces the same ``PointingRayCandidate``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Optional, Tuple

# A 3D point is represented as a 3-tuple of floats.
Point3D = Tuple[float, float, float]


# ---------------------------------------------------------------------------
# Public dataclass
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class PointingRayCandidate:
    """A pointing-ray candidate produced by :func:`compute_pointing_ray`.

    Attributes
    ----------
    origin_3d:
        The 3D point where the ray starts (typically the hand, falling
        back to the wrist). ``None`` when the candidate was rejected
        because the available joints could not form a valid ray.
    direction_3d:
        The unit 3D vector that the arm is pointing along
        (fused SEW axis, or a partial-joint fallback). ``None`` when
        the candidate was rejected.
    confidence:
        A ``[0.0, 1.0]`` confidence score. ``0.0`` means the
        candidate was rejected (``fallback_used == "insufficient"``);
        higher values indicate a higher-quality arm axis estimate.
    fallback_used:
        Free-form string describing which fallback rule was applied.
        For the v1 ladder this is one of:

        * ``"sew_hand"``          - full SEW + hand cue
        * ``"sew"``               - SEW without hand
        * ``"elbow_wrist"``       - EW fallback (no shoulder)
        * ``"shoulder_wrist"``    - SW fallback (no elbow)
        * ``"insufficient"``      - not enough joints to form a ray

        The string is intentionally free-form so additional rules can
        grow over time without changing the dataclass shape.
    """

    origin_3d: Optional[Point3D]
    direction_3d: Optional[Point3D]
    confidence: float
    fallback_used: str
    source: str
    body_confidence: float
    finger_confidence: float

    def __init__(
        self,
        origin_3d: Optional[Point3D] = None,
        direction_3d: Optional[Point3D] = None,
        confidence: float = 0.0,
        fallback_used: str = "insufficient",
        source: str = "insufficient",
        body_confidence: float = 0.0,
        finger_confidence: float = 0.0,
    ) -> None:
        # Use object.__setattr__ because the dataclass is frozen.
        object.__setattr__(self, "origin_3d", origin_3d)
        object.__setattr__(self, "direction_3d", direction_3d)
        object.__setattr__(self, "confidence", float(confidence))
        object.__setattr__(self, "fallback_used", str(fallback_used))
        object.__setattr__(self, "source", str(source))
        object.__setattr__(self, "body_confidence", float(body_confidence))
        object.__setattr__(self, "finger_confidence", float(finger_confidence))

    # ----- convenience predicates -----

    @property
    def is_accepted(self) -> bool:
        """``True`` when the candidate has a usable ray and confidence > 0."""
        return (
            self.origin_3d is not None
            and self.direction_3d is not None
            and self.confidence > 0.0
        )


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------


def compute_pointing_ray(
    joints: Mapping[str, Optional[object]],
) -> PointingRayCandidate:
    """Compute a pointing-ray candidate from upper-body joint observations.

    Parameters
    ----------
    joints:
        A mapping with the optional keys ``"shoulder"``, ``"elbow"``,
        ``"wrist"`` and ``"hand"``. Each value must be a 3-element
        iterable of real numbers (e.g. ``(x, y, z)``) expressed in the
        same 3D frame. Missing keys, ``None`` values, wrong-length
        sequences, non-numeric entries and entries containing ``NaN`` /
        ``inf`` are all treated as "this joint is not available".

    Returns
    -------
    PointingRayCandidate
        A populated candidate for the highest-priority rule that
        applies (see module docstring for the full ladder). When no
        rule applies, the returned candidate has
        ``confidence == 0.0`` and ``fallback_used == "insufficient"``.
    """
    shoulder = _coerce_point3d(joints.get("shoulder"))
    elbow = _coerce_point3d(joints.get("elbow"))
    wrist = _coerce_point3d(joints.get("wrist"))
    hand = _coerce_point3d(joints.get("hand"))
    index_mcp = _coerce_point3d(joints.get("index_mcp"))
    index_pip = _coerce_point3d(joints.get("index_pip"))
    index_tip = _coerce_point3d(joints.get("index_tip"))

    body_candidate = _body_pointing_ray(shoulder, elbow, wrist, hand)
    if not body_candidate.is_accepted:
        return body_candidate

    finger_direction, finger_confidence = _finger_direction(
        index_mcp=index_mcp,
        index_pip=index_pip,
        index_tip=index_tip,
        body_direction=body_candidate.direction_3d,
    )
    if finger_direction is None or body_candidate.direction_3d is None:
        return body_candidate
    fused_direction = _fuse_directions(
        body_candidate.direction_3d,
        finger_direction,
        finger_confidence,
    )
    if fused_direction is None:
        return body_candidate
    confidence = min(1.0, body_candidate.confidence + (0.05 * finger_confidence))
    return PointingRayCandidate(
        origin_3d=body_candidate.origin_3d,
        direction_3d=fused_direction,
        confidence=confidence,
        fallback_used=body_candidate.fallback_used,
        source="body_plus_finger",
        body_confidence=body_candidate.body_confidence,
        finger_confidence=finger_confidence,
    )


def _body_pointing_ray(
    shoulder: Optional[Point3D],
    elbow: Optional[Point3D],
    wrist: Optional[Point3D],
    hand: Optional[Point3D],
) -> PointingRayCandidate:

    # Rule 1: full SEW + hand cue.
    if shoulder and elbow and wrist and hand:
        direction = _sew_fused_direction(shoulder, elbow, wrist)
        if direction is not None:
            return PointingRayCandidate(
                origin_3d=hand,
                direction_3d=direction,
                confidence=0.95,
                fallback_used="sew_hand",
                source="body_only",
                body_confidence=0.95,
            )

    # Rule 2: SEW only (no hand).
    if shoulder and elbow and wrist:
        direction = _sew_fused_direction(shoulder, elbow, wrist)
        if direction is not None:
            return PointingRayCandidate(
                origin_3d=wrist,
                direction_3d=direction,
                confidence=0.90,
                fallback_used="sew",
                source="body_only",
                body_confidence=0.90,
            )

    # Rule 3: EW only (no shoulder, no hand).
    if elbow and wrist:
        direction = _normalize_subtract(wrist, elbow)
        if direction is not None:
            return PointingRayCandidate(
                origin_3d=wrist,
                direction_3d=direction,
                confidence=0.60,
                fallback_used="elbow_wrist",
                source="body_only",
                body_confidence=0.60,
            )

    # Rule 4: SW only (no elbow, no hand).
    if shoulder and wrist:
        direction = _normalize_subtract(wrist, shoulder)
        if direction is not None:
            return PointingRayCandidate(
                origin_3d=wrist,
                direction_3d=direction,
                confidence=0.60,
                fallback_used="shoulder_wrist",
                source="body_only",
                body_confidence=0.60,
            )

    # Rule 5: insufficient joints (no shoulder, or only E, or only H,
    # or fingertip-only, or empty input, or zero-length direction).
    return PointingRayCandidate(
        origin_3d=None,
        direction_3d=None,
        confidence=0.0,
        fallback_used="insufficient",
        source="insufficient",
        body_confidence=0.0,
        finger_confidence=0.0,
    )


def _finger_direction(
    *,
    index_mcp: Optional[Point3D],
    index_pip: Optional[Point3D],
    index_tip: Optional[Point3D],
    body_direction: Optional[Point3D],
) -> Tuple[Optional[Point3D], float]:
    if body_direction is None or index_tip is None:
        return None, 0.0
    candidate_direction: Optional[Point3D] = None
    confidence = 0.0
    if index_mcp is not None and index_tip is not None:
        candidate_direction = _normalize_subtract(index_tip, index_mcp)
        confidence = 0.75
    elif index_pip is not None and index_tip is not None:
        candidate_direction = _normalize_subtract(index_tip, index_pip)
        confidence = 0.60
    if candidate_direction is None:
        return None, 0.0
    alignment = _dot(body_direction, candidate_direction)
    if alignment < 0.5:
        return None, 0.0
    if index_mcp is not None and index_pip is not None:
        base_direction = _normalize_subtract(index_pip, index_mcp)
        if base_direction is not None:
            straightness = max(0.0, _dot(base_direction, candidate_direction))
            confidence += 0.20 * straightness
    confidence *= max(0.0, alignment)
    return candidate_direction, min(1.0, confidence)


def _fuse_directions(
    body_direction: Point3D,
    finger_direction: Point3D,
    finger_confidence: float,
) -> Optional[Point3D]:
    finger_weight = max(0.0, min(0.40, finger_confidence * 0.40))
    body_weight = 1.0 - finger_weight
    return _normalize(
        (body_direction[0] * body_weight) + (finger_direction[0] * finger_weight),
        (body_direction[1] * body_weight) + (finger_direction[1] * finger_weight),
        (body_direction[2] * body_weight) + (finger_direction[2] * finger_weight),
    )


def _dot(a: Point3D, b: Point3D) -> float:
    return (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2])


# ---------------------------------------------------------------------------
# Internal helpers (pure-math, no side effects)
# ---------------------------------------------------------------------------


def _coerce_point3d(value: object) -> Optional[Point3D]:
    """Return ``value`` as a 3-tuple of finite floats, or ``None``.

    Returns ``None`` for ``None``, wrong-length iterables, non-numeric
    entries, and entries containing ``NaN`` or ``inf``. This is the
    single point at which "is this joint usable?" is decided.
    """
    if value is None:
        return None
    try:
        iterator = iter(value)  # type: ignore[arg-type]
    except TypeError:
        return None
    coords: list[float] = []
    for component in iterator:
        # ``bool`` is a subclass of ``int`` in Python; reject it so we
        # never accidentally treat ``True``/``False`` as coordinates.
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


def _sew_fused_direction(
    shoulder: Point3D,
    elbow: Point3D,
    wrist: Point3D,
) -> Optional[Point3D]:
    """Return the v1 fused arm axis ``normalize((E - S) + (W - E)) / 2``.

    The /2 is a constant scale and is dropped before normalization.
    Returns ``None`` for the degenerate case where the three joints
    are collinear with the shoulder (the average vector has zero
    norm), so the caller can fall through to a lower-priority rule.
    """
    sx, sy, sz = shoulder
    ex, ey, ez = elbow
    wx, wy, wz = wrist
    vx = (ex - sx) + (wx - ex)  # = wx - sx
    vy = (ey - sy) + (wy - ey)  # = wy - sy
    vz = (ez - sz) + (wz - ez)  # = wz - sz
    return _normalize(vx, vy, vz)


def _normalize_subtract(p: Point3D, q: Point3D) -> Optional[Point3D]:
    """Return ``normalize(p - q)`` or ``None`` if the difference is zero."""
    return _normalize(p[0] - q[0], p[1] - q[1], p[2] - q[2])


def _normalize(x: float, y: float, z: float) -> Optional[Point3D]:
    """Return the unit vector ``(x, y, z)`` or ``None`` if its norm is ~0.

    The threshold is intentionally very small (1e-9) so that a SEW
    vector like (0.0001, 0, 0) still produces a usable direction;
    only a *truly* degenerate (all-zero) or numerical-noise direction
    is rejected. Anything rejected here drops into the
    ``"insufficient"`` rule.
    """
    norm = math.sqrt(x * x + y * y + z * z)
    if not math.isfinite(norm) or norm < 1e-9:
        return None
    inv = 1.0 / norm
    return (x * inv, y * inv, z * inv)
