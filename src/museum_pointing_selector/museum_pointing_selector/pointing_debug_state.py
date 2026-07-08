"""Pointing-resolution debug state for the museum pointing selector.

This module defines :class:`PointingDebugState`, the dataclass payload
that the museum pointing-selector node publishes on the
``/museum_pointing/debug`` topic. The topic itself is typed as
``std_msgs/String`` and the dataclass body is serialised to a JSON
string. Keeping the shape in pure Python (no ``.msg`` build step) lets
the same definition be imported by:

  * the ROS node that publishes the debug topic at runtime,
  * the standalone harness script that demonstrates the data shape
    without needing a running ROS 2 stack,
  * unit tests that need to construct and inspect debug payloads.

The debug topic is an intermediate, *advisory* channel. Subscribing to
it must never affect the museum-guide ``/sign`` exhibit-selection
contract. The schema below was frozen for plan task-7.

Three states are explicit and mutually exclusive:

  * ``CANDIDATE``: a resolved exhibit candidate exists. The payload
    carries an ``exhibit_id``, a ``confidence`` in ``[0.0, 1.0]``, and
    the pointing-ray origin/direction expressed in ``frame_id``
    (typically ``map``).
  * ``NO_RESULT``: no resolved candidate. Typical ``reason`` codes are
    ``arm_withdrawn`` (no arm visible in the frame), ``no_joints``
    (body detector ran but the required shoulder/elbow/wrist joints
    were not observed), ``ambiguous_exhibit_hit`` (multiple exhibits
    remain plausible and the selector refuses to force a choice), or
    ``no_exhibit_hit`` (the ray did not
    intersect any annotated exhibit). ``confidence`` is fixed at
    ``0.0`` and the ray fields are absent.
  * ``TF_FAILURE``: the ``map -> camera_link`` transform is
    unavailable. The geometry produced a ray in ``camera_link`` but it
    could not be lifted into ``map`` space, so the candidate is
    withheld from ``/sign``. ``confidence`` is fixed at ``0.0`` and
    the ray fields are absent.

Usage
-----

Programmatic construction:

    >>> from museum_pointing_selector.pointing_debug_state import (
    ...     PointingDebugState,
    ...     REASON_RESOLVED,
    ...     REASON_NO_EXHIBIT_HIT,
    ...     REASON_TF_UNAVAILABLE,
    ... )
    >>> hit = PointingDebugState.candidate(
    ...     exhibit_id="exhibit_002",
    ...     confidence=0.87,
    ...     reason=REASON_RESOLVED,
    ...     ray_origin_3d=(1.25, -0.40, 1.60),
    ...     ray_direction_3d=(0.10, 0.05, 0.99),
    ...     frame_id="map",
    ...     header_stamp=1700000000.0,
    ... )
    >>> hit.to_json()  # doctest: +ELLIPSIS
    '{"state": "CANDIDATE", ...}'

Round-trip via JSON (for the ROS ``std_msgs/String.data`` field):

    >>> raw = hit.to_json()
    >>> restored = PointingDebugState.from_json(raw)
    >>> restored.exhibit_id
    'exhibit_002'

Running the standalone harness script (no ROS required):

    $ python3 -m museum_pointing_selector.publish_debug_sample

The harness prints one JSON line per state to stdout and writes the
two required task-7 evidence files to
``/root/robot_ws/.omo/evidence/``.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple


# ---------------------------------------------------------------------------
# Public constants
# ---------------------------------------------------------------------------

#: Default debug topic name. Mirrors the launch arg ``debug_topic``
#: declared in ``museum_pointing_selector.launch.py``.
DEFAULT_DEBUG_TOPIC: str = "/museum_pointing/debug"

#: Default frame the ray is expressed in. The plan commits to map-space
#: resolution. The ROS node overrides this only if the operator changes
#: the launch configuration.
DEFAULT_FRAME_ID: str = "map"


class PointingDebugStateKind(str, Enum):
    """The mutually exclusive states a ``PointingDebugState`` may carry.

    Inheriting from ``str`` makes JSON serialisation cheap (the value is
    just the enum name) while still giving callers a real Python enum
    to switch on.
    """

    CANDIDATE = "CANDIDATE"
    NO_RESULT = "NO_RESULT"
    TF_FAILURE = "TF_FAILURE"


#: Convenience aliases for the supported ``reason`` strings. They are
#: intentionally short and machine-readable so downstream tooling can
#: switch on them without parsing prose.
REASON_RESOLVED: str = "resolved"
REASON_ARM_WITHDRAWN: str = "arm_withdrawn"
REASON_NO_JOINTS: str = "no_joints"
REASON_AMBIGUOUS_EXHIBIT_HIT: str = "ambiguous_exhibit_hit"
REASON_NO_EXHIBIT_HIT: str = "no_exhibit_hit"
REASON_TF_UNAVAILABLE: str = "tf_unavailable"

#: All known reason codes. The dataclass does not enforce membership
#: (callers may invent new ones during development), but the canonical
#: set is documented here for grep-ability and JSON-schema work.
KNOWN_REASONS: Tuple[str, ...] = (
    REASON_RESOLVED,
    REASON_ARM_WITHDRAWN,
    REASON_NO_JOINTS,
    REASON_AMBIGUOUS_EXHIBIT_HIT,
    REASON_NO_EXHIBIT_HIT,
    REASON_TF_UNAVAILABLE,
)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _is_finite_number(value: Any) -> bool:
    """Return True iff ``value`` is a real, finite, scalar number.

    Booleans are rejected because ``bool`` is a subclass of ``int`` in
    Python. Strings and ``None`` are also rejected. Mirrors the helper
    used by :mod:`museum_pointing_selector.semantic_map_validator`.
    """
    if isinstance(value, bool):
        return False
    if not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value))


def _coerce_xyz(values: Optional[Sequence[float]]) -> Optional[List[float]]:
    """Validate and normalise a 3-vector. Returns ``None`` for ``None``.

    Raises :class:`ValueError` if the input is not a 3-element sequence
    of finite numbers. The output is always a fresh ``list`` so the
    dataclass can be safely mutated without aliasing the caller's data.
    """
    if values is None:
        return None
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError(
            f"3-vector must be a 3-element sequence, got {type(values).__name__} "
            f"of length {len(values) if hasattr(values, '__len__') else '?'}"
        )
    out: List[float] = []
    for idx, component in enumerate(values):
        if not _is_finite_number(component):
            raise ValueError(
                f"3-vector component [{idx}] must be a finite number, got {component!r}"
            )
        out.append(float(component))
    return out


def _clamp_unit_interval(value: float) -> float:
    """Clamp ``value`` to ``[0.0, 1.0]`` (matching confidence semantics)."""
    if not _is_finite_number(value):
        raise ValueError(f"confidence must be a finite number, got {value!r}")
    if value < 0.0:
        return 0.0
    if value > 1.0:
        return 1.0
    return float(value)


# ---------------------------------------------------------------------------
# Public dataclass
# ---------------------------------------------------------------------------


@dataclass
class PointingDebugState:
    """Debug payload for the museum-pointing selector.

    The dataclass is intentionally permissive: factory class-methods
    :meth:`candidate`, :meth:`no_result` and :meth:`tf_failure` apply
    the per-state invariants (which fields may be non-empty, which must
    be zero/absent). Direct construction is supported for tests and
    deserialisation via :meth:`from_json` / :meth:`from_dict`.

    Attributes
    ----------
    state:
        One of :class:`PointingDebugStateKind` values: ``CANDIDATE``,
        ``NO_RESULT``, or ``TF_FAILURE``. Stored as the raw string to
        keep the JSON round-trip loss-less and language-portable.
    exhibit_id:
        Resolved exhibit identifier, present iff ``state == CANDIDATE``.
        Must be a non-empty string when set.
    confidence:
        Float in ``[0.0, 1.0]``. ``0.0`` for ``NO_RESULT`` and
        ``TF_FAILURE``; positive only for ``CANDIDATE``.
    reason:
        Short, machine-readable reason code (e.g. ``arm_withdrawn``,
        ``no_joints``, ``no_exhibit_hit``, ``tf_unavailable``,
        ``resolved``). Always present.
    ray_origin_3d:
        Three floats ``(x, y, z)`` for the pointing-ray origin in
        ``frame_id``; present iff geometry succeeded (i.e. only for
        ``CANDIDATE``). ``None`` for ``NO_RESULT`` and ``TF_FAILURE``.
    ray_direction_3d:
        Three floats ``(x, y, z)`` for the pointing-ray direction in
        ``frame_id``; same presence rule as ``ray_origin_3d``. The
        direction is **not** required to be unit-length: the consumer
        should normalise before intersecting.
    header_stamp:
        ROS-style timestamp as float seconds since the Unix epoch.
        Provided for every state so subscribers can correlate
        messages with upstream detector/transform availability.
    frame_id:
        The frame the ray would be expressed in (typically ``map``).
        Always present.
    """

    state: str
    exhibit_id: Optional[str] = None
    confidence: float = 0.0
    reason: str = ""
    ray_origin_3d: Optional[List[float]] = None
    ray_direction_3d: Optional[List[float]] = None
    header_stamp: float = 0.0
    frame_id: str = DEFAULT_FRAME_ID

    # ------------------------------------------------------------------
    # Validation
    # ------------------------------------------------------------------

    def _validate(self) -> None:
        """Apply per-state invariants. Raises ``ValueError`` on violation.

        Called automatically by the factory methods and by
        :meth:`from_dict` / :meth:`from_json`. Direct construction
        bypasses validation for advanced/test use cases.
        """
        if self.state not in PointingDebugStateKind.__members__:
            raise ValueError(
                f"state must be one of {[k.value for k in PointingDebugStateKind]}, "
                f"got {self.state!r}"
            )

        # Reason must always be a non-empty string.
        if not isinstance(self.reason, str) or not self.reason:
            raise ValueError(
                f"reason must be a non-empty string, got {self.reason!r}"
            )

        # frame_id must always be a non-empty string.
        if not isinstance(self.frame_id, str) or not self.frame_id:
            raise ValueError(
                f"frame_id must be a non-empty string, got {self.frame_id!r}"
            )

        # header_stamp must be a finite number when provided.
        if not _is_finite_number(self.header_stamp):
            raise ValueError(
                f"header_stamp must be a finite number, got {self.header_stamp!r}"
            )

        if self.state == PointingDebugStateKind.CANDIDATE.value:
            if not isinstance(self.exhibit_id, str) or not self.exhibit_id:
                raise ValueError(
                    "exhibit_id is required and must be a non-empty string "
                    "when state == CANDIDATE"
                )
            # Confidence is clamped (rather than rejected) to tolerate
            # floating-point rounding from the geometry core.
            self.confidence = _clamp_unit_interval(self.confidence)
            if self.ray_origin_3d is None or self.ray_direction_3d is None:
                raise ValueError(
                    "ray_origin_3d and ray_direction_3d are required when "
                    "state == CANDIDATE"
                )
            # Re-coerce (in case the caller set non-finite values).
            self.ray_origin_3d = _coerce_xyz(self.ray_origin_3d)
            self.ray_direction_3d = _coerce_xyz(self.ray_direction_3d)
        else:
            # NO_RESULT and TF_FAILURE must NOT carry a candidate id
            # or a non-zero confidence, and must NOT carry ray fields.
            if self.exhibit_id is not None:
                raise ValueError(
                    f"exhibit_id must be null when state == {self.state}"
                )
            if not math.isclose(self.confidence, 0.0, abs_tol=1e-9):
                raise ValueError(
                    f"confidence must be 0.0 when state == {self.state}, "
                    f"got {self.confidence!r}"
                )
            if self.ray_origin_3d is not None or self.ray_direction_3d is not None:
                raise ValueError(
                    f"ray_origin_3d and ray_direction_3d must be null when "
                    f"state == {self.state}"
                )

    # ------------------------------------------------------------------
    # Factory methods
    # ------------------------------------------------------------------

    @classmethod
    def candidate(
        cls,
        exhibit_id: str,
        confidence: float,
        reason: str,
        ray_origin_3d: Sequence[float],
        ray_direction_3d: Sequence[float],
        frame_id: str = DEFAULT_FRAME_ID,
        header_stamp: Optional[float] = None,
    ) -> "PointingDebugState":
        """Build a validated :class:`PointingDebugState` in CANDIDATE state.

        Parameters
        ----------
        exhibit_id:
            Resolved exhibit identifier. Must be a non-empty string.
        confidence:
            Confidence in ``[0.0, 1.0]``. Out-of-range values are
            clamped rather than rejected (the upstream geometry core
            may emit values like ``1.0000001``).
        reason:
            Machine-readable reason code. ``REASON_RESOLVED`` is the
            canonical value for a successful hit, but callers may
            supply a more specific code (e.g. ``"resolved_via_ray"``).
        ray_origin_3d, ray_direction_3d:
            Two 3-element sequences of finite floats.
        frame_id:
            Frame the ray is expressed in. Defaults to ``"map"``.
        header_stamp:
            Optional float-seconds timestamp. ``None`` (default) means
            ``time.time()`` at construction time.
        """
        state = cls(
            state=PointingDebugStateKind.CANDIDATE.value,
            exhibit_id=exhibit_id,
            confidence=confidence,
            reason=reason,
            ray_origin_3d=_coerce_xyz(ray_origin_3d),
            ray_direction_3d=_coerce_xyz(ray_direction_3d),
            frame_id=frame_id,
            header_stamp=time.time() if header_stamp is None else float(header_stamp),
        )
        state._validate()
        return state

    @classmethod
    def no_result(
        cls,
        reason: str,
        frame_id: str = DEFAULT_FRAME_ID,
        header_stamp: Optional[float] = None,
    ) -> "PointingDebugState":
        """Build a validated :class:`PointingDebugState` in NO_RESULT state.

        ``reason`` should be one of :data:`REASON_ARM_WITHDRAWN`,
        :data:`REASON_NO_JOINTS`, or :data:`REASON_NO_EXHIBIT_HIT` for
        the typical cases, but the factory accepts any non-empty
        string.
        """
        state = cls(
            state=PointingDebugStateKind.NO_RESULT.value,
            confidence=0.0,
            reason=reason,
            ray_origin_3d=None,
            ray_direction_3d=None,
            frame_id=frame_id,
            header_stamp=time.time() if header_stamp is None else float(header_stamp),
        )
        state._validate()
        return state

    @classmethod
    def tf_failure(
        cls,
        reason: str = REASON_TF_UNAVAILABLE,
        frame_id: str = DEFAULT_FRAME_ID,
        header_stamp: Optional[float] = None,
    ) -> "PointingDebugState":
        """Build a validated :class:`PointingDebugState` in TF_FAILURE state.

        The default ``reason`` is :data:`REASON_TF_UNAVAILABLE`.
        Callers may supply a more specific code (e.g.
        ``"tf_unavailable_camera_to_map"``) when useful.
        """
        state = cls(
            state=PointingDebugStateKind.TF_FAILURE.value,
            confidence=0.0,
            reason=reason,
            ray_origin_3d=None,
            ray_direction_3d=None,
            frame_id=frame_id,
            header_stamp=time.time() if header_stamp is None else float(header_stamp),
        )
        state._validate()
        return state

    # ------------------------------------------------------------------
    # Serialisation
    # ------------------------------------------------------------------

    def to_dict(self) -> Dict[str, Any]:
        """Render the payload as a plain ``dict`` suitable for ``json``.

        Optional fields are dropped when unset so the on-the-wire JSON
        contains only the fields mandated by the per-state contract.
        """
        payload: Dict[str, Any] = {
            "state": self.state,
            "reason": self.reason,
            "confidence": float(self.confidence),
            "frame_id": self.frame_id,
            "header_stamp": float(self.header_stamp),
        }
        if self.exhibit_id is not None:
            payload["exhibit_id"] = self.exhibit_id
        if self.ray_origin_3d is not None:
            payload["ray_origin_3d"] = list(self.ray_origin_3d)
        if self.ray_direction_3d is not None:
            payload["ray_direction_3d"] = list(self.ray_direction_3d)
        return payload

    def to_json(self) -> str:
        """Serialise to a JSON string. The body is the ``std_msgs/String`` payload.

        Uses ``sort_keys=True`` so byte-for-byte equality of two
        semantically identical payloads is preserved (useful for tests
        and golden-file comparisons).
        """
        return json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "PointingDebugState":
        """Build (and validate) a state from a parsed JSON object."""
        if not isinstance(data, Mapping):
            raise ValueError(
                f"PointingDebugState payload must be a JSON object, got "
                f"{type(data).__name__}"
            )
        # Use direct construction (not a factory) so from_dict can
        # round-trip any subset of fields without re-clobbering them.
        state = cls(
            state=str(data.get("state", "")),
            exhibit_id=data.get("exhibit_id"),
            confidence=float(data.get("confidence", 0.0)),
            reason=str(data.get("reason", "")),
            ray_origin_3d=_coerce_xyz(data.get("ray_origin_3d")),
            ray_direction_3d=_coerce_xyz(data.get("ray_direction_3d")),
            header_stamp=float(data.get("header_stamp", 0.0)),
            frame_id=str(data.get("frame_id", DEFAULT_FRAME_ID)),
        )
        state._validate()
        return state

    @classmethod
    def from_json(cls, payload: str) -> "PointingDebugState":
        """Build (and validate) a state from a raw JSON string."""
        try:
            data = json.loads(payload)
        except json.JSONDecodeError as exc:
            raise ValueError(
                f"PointingDebugState payload is not valid JSON: {exc}"
            ) from exc
        return cls.from_dict(data)


__all__ = [
    "DEFAULT_DEBUG_TOPIC",
    "DEFAULT_FRAME_ID",
    "KNOWN_REASONS",
    "PointingDebugState",
    "PointingDebugStateKind",
    "REASON_ARM_WITHDRAWN",
    "REASON_AMBIGUOUS_EXHIBIT_HIT",
    "REASON_NO_EXHIBIT_HIT",
    "REASON_NO_JOINTS",
    "REASON_RESOLVED",
    "REASON_TF_UNAVAILABLE",
]
