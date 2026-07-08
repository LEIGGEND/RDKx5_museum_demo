"""TF validation for the museum pointing selector (plan task-9).

This module implements the explicit runtime validation for the
``map -> camera_link`` transform path that the museum pointing
selector depends on. If the path is missing, the selector MUST report
it deterministically (debug state, log) and MUST NOT forward anything
to ``/sign`` (see plan tasks 9, 11, 13).

The module is intentionally narrow:

* :class:`TfStatus` is a plain dataclass carrying the machine-actionable
  result - ``available``, ``missing_edges`` in ``source -> target``
  form, and a human-readable ``last_error``.
* :func:`validate_map_to_camera_link` is a thin wrapper around
  :meth:`tf2_ros.buffer.Buffer.can_transform`. It does NOT own the
  buffer, does NOT spin ``rclpy``, and does NOT log. The caller is
  responsible for those concerns.

The function is safe to call repeatedly (selector node calls it on
init and re-checks periodically). Each call is bounded by
``timeout_sec`` via the ``Buffer.can_transform(timeout=...)`` argument,
so a missing transform cannot stall the selector indefinitely.

Why a wrapper if the call is one line?
--------------------------------------

* The wrapper gives the rest of the system a single, versioned
  function signature to depend on. The underlying ROS API can change
  without rippling through every caller.
* The wrapper normalises the result into a typed dataclass and
  guarantees the ``source -> target`` edge string format that
  operators, runbooks, and the memory checkpoint (plan task-15) can
  grep for. Raw ``can_transform`` return values are not.
* The wrapper provides a deterministic, testable error-handling
  surface (it catches exceptions, formats them, never raises).

Usage from the selector node (plan task-11+):

    from tf2_ros.buffer import Buffer
    from tf2_ros.transform_listener import TransformListener
    from museum_pointing_selector.tf_validation import (
        validate_map_to_camera_link,
    )

    self._tf_buffer = Buffer()
    self._tf_listener = TransformListener(self._tf_buffer, self)
    ...
    status = validate_map_to_camera_link(
        self._tf_buffer,
        target_frame="camera_link",
        source_frame="map",
        timeout_sec=1.0,
    )
    if not status.available:
        self._publish_debug_tf_failure(status)

Testing
-------

The wrapper is decoupled from ``rclpy`` runtime. Tests can pass a
trivial stub whose ``can_transform`` method is a plain Python function
- see ``test/test_tf_validation.py``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, List, Optional

from rclpy.duration import Duration
from rclpy.time import Time


# ---------------------------------------------------------------------------
# Public dataclass
# ---------------------------------------------------------------------------


@dataclass
class TfStatus:
    """Result of a TF-path validation check.

    Attributes
    ----------
    available:
        ``True`` if the requested transform is reachable from
        ``source_frame`` to ``target_frame`` within ``timeout_sec``.
        ``False`` otherwise. When ``False``, ``missing_edges`` always
        contains at least one entry (so callers do not have to special-
        case an "unreachable with no diagnostic" outcome).
    missing_edges:
        Machine-actionable list of missing transforms, each rendered
        as ``"<source> -> <target>"``. The canonical example for the
        museum pointing selector is ``"map -> camera_link"``. Multiple
        entries are possible if a future caller asks the validator
        about a multi-leg path.
    last_error:
        Free-form, human-readable explanation of the most recent
        failure. ``None`` when ``available`` is ``True``. The string
        is intentionally a single short line so it can be logged
        without truncation and embedded in evidence files.
    """

    available: bool
    missing_edges: List[str] = field(default_factory=list)
    last_error: Optional[str] = None


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def format_missing_edge(source_frame: str, target_frame: str) -> str:
    """Render one missing TF edge in the canonical ``"source -> target"`` form.

    The arrow uses ``" -> "`` (space, hyphen, greater-than, space) so the
    output is grep-friendly and visually unambiguous in runbook snippets
    and evidence files.
    """
    return f"{source_frame} -> {target_frame}"


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------


def validate_map_to_camera_link(
    buffer: Any,
    target_frame: str = "camera_link",
    source_frame: str = "map",
    timeout_sec: float = 1.0,
) -> TfStatus:
    """Check whether ``source_frame`` can be transformed into ``target_frame``.

    This is the canonical entry point for plan task-9. The default
    argument names match the museum-pointing runtime: the selector
    needs ``map -> camera_link`` so it can lift a stereo-ray from
    camera-space into map-space and intersect annotated exhibits.

    Parameters
    ----------
    buffer:
        A live :class:`tf2_ros.buffer.Buffer` (or a duck-typed
        equivalent with a ``can_transform`` method, used by unit
        tests). The buffer is **not** owned by this function - the
        caller keeps it alive and is responsible for feeding it via
        a :class:`tf2_ros.transform_listener.TransformListener`.
    target_frame:
        The destination frame. The selector defaults to
        ``"camera_link"`` because that is the frame StereoNetNode
        publishes in (see ``stereo/run_stereo.sh``).
    source_frame:
        The origin frame. The selector defaults to ``"map"`` because
        exhibit annotations are expressed in ``map`` and the resolver
        needs to lift camera-space rays into that frame.
    timeout_sec:
        Maximum wallclock seconds ``Buffer.can_transform`` may wait
        for the transform to become available. Default ``1.0`` per
        the plan task-9 contract. Negative or zero values are
        normalised to ``0.0`` (a single, non-blocking poll).

    Returns
    -------
    TfStatus
        ``available=True`` on success. On failure,
        ``available=False`` with a single-entry ``missing_edges`` of
        the form ``"<source> -> <target>"`` and a non-empty
        ``last_error``. The function never raises - it always
        returns a :class:`TfStatus` so the caller can route the
        outcome to the debug path deterministically.
    """
    # Defensive: a None buffer is a programming error, but treat it as
    # "missing" rather than raising so the selector can keep running
    # and surface the failure on the debug topic.
    if buffer is None:
        return TfStatus(
            available=False,
            missing_edges=[format_missing_edge(source_frame, target_frame)],
            last_error="tf buffer is None",
        )

    # Clamp timeout. can_transform treats 0 as "do not block", which
    # is the right semantics for a negative or zero caller input.
    try:
        timeout_value = float(timeout_sec)
    except (TypeError, ValueError):
        timeout_value = 0.0
    if timeout_value < 0.0:
        timeout_value = 0.0
    timeout = Duration(seconds=timeout_value)

    # Build the requested time. Time() is "now" in rclpy. We avoid
    # the legacy rclpy.time.Time(seconds=0) shortcut because the
    # default-constructed Time has well-defined "latest" semantics in
    # tf2_ros.
    try:
        ok = buffer.can_transform(
            target_frame=target_frame,
            source_frame=source_frame,
            time=Time(),
            timeout=timeout,
        )
    except Exception as exc:  # noqa: BLE001 - we explicitly want to
        # swallow any tf2_ros internal exception and surface it as a
        # structured TfStatus. The debug topic is the right place
        # for the selector to report the failure; raising would
        # instead tear down the node.
        return TfStatus(
            available=False,
            missing_edges=[format_missing_edge(source_frame, target_frame)],
            last_error=f"can_transform raised: {exc!r}",
        )

    if ok:
        return TfStatus(available=True)

    return TfStatus(
        available=False,
        missing_edges=[format_missing_edge(source_frame, target_frame)],
        last_error=(
            f"can_transform returned False within {timeout_value:.3f}s "
            f"for edge {format_missing_edge(source_frame, target_frame)}"
        ),
    )


__all__ = [
    "TfStatus",
    "format_missing_edge",
    "validate_map_to_camera_link",
]
