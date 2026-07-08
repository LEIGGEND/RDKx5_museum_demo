"""Stability gate for the museum pointing selector.

This module implements :class:`StabilityGate`, a pure-Python stateful
component that turns a stream of raw debug-topic candidate states
(``PointingDebugState`` instances produced by the upstream geometry
core) into a stream of stable confirmed exhibit ids suitable for
forwarding to the ``/sign`` topic.

Public surface
--------------

``StabilityGate`` is the only public class. It accepts candidate
``PointingDebugState`` objects via :meth:`StabilityGate.update` and
returns the exhibit id of a stable confirmed hit on the call that
crosses the hold window, otherwise ``None``. The caller (the ROS node
in plan task-13) is responsible for wrapping the returned id into the
required ``EXHIBIT:{id}`` payload format and publishing it on
``/sign``. The gate never publishes, never logs, and never mutates the
candidate it receives.

States observed on each call
----------------------------

The gate only knows the four observable outcomes that ``update()``
may produce. The exact transition table is documented in the
:meth:`StabilityGate.update` docstring; the high-level summary is:

  * a stable id is returned on the call that crosses the hold window
    (and only on that call -- the same id is returned at most once
    per arming);
  * ``None`` is returned while the hold window is filling;
  * ``None`` is returned when the candidate stream oscillates faster
    than ``oscillation_window`` distinct ids per ``hold_window_sec``;
  * ``None`` is returned when no ``update()`` call has been seen for
    longer than ``rearm_idle_sec`` (the gate has re-armed) -- but the
    very next call after that gap is allowed to start a new hold
    window.

Determinism and testing
-----------------------

The gate uses :func:`time.monotonic` for elapsed-time tracking by
default. Tests can inject a fake clock by passing
``clock=callable`` to the constructor. The callable must return a
float seconds value and must be monotonically non-decreasing across
calls within a single gate instance; nothing in this module validates
that contract beyond the constructor's basic type check, so callers
are responsible for providing a sane clock.

The gate is decoupled from ROS and the geometry core, so it can be
imported and unit-tested without a running ROS 2 stack.
"""

from __future__ import annotations

import time
from collections import deque
from typing import Callable, Deque, Optional, Tuple

from .pointing_debug_state import (
    PointingDebugState,
    PointingDebugStateKind,
)


# Type alias for the injectable clock. It returns a float seconds
# value, by contract monotonically non-decreasing across calls within
# a single gate instance.
ClockCallable = Callable[[], float]


class StabilityGate:
    """Stateful gate that turns a candidate stream into stable hit ids.

    The gate is pure-Python and has no ``rclpy`` dependency. The
    typical caller pattern is::

        gate = StabilityGate()
        for candidate in candidate_stream:  # PointingDebugState per call
            stable_id = gate.update(candidate)
            if stable_id is not None:
                publish_to_sign(f"EXHIBIT:{stable_id}")

    Parameters
    ----------
    hold_window_sec:
        Number of seconds the gate must observe the same exhibit id
        at or above ``min_confidence`` before returning it. Must be
        strictly positive. Default ``1.0``.
    min_confidence:
        Minimum confidence for an incoming ``CANDIDATE`` to be
        considered a "real" candidate. ``CANDIDATE`` payloads below
        this threshold are treated as no-result and do not advance
        the hold window. Must be in ``[0.0, 1.0]``. Default ``0.7``.
    oscillation_window:
        Maximum number of distinct candidate ids permitted within
        the most recent ``hold_window_sec`` window before the gate
        is forced silent. Strictly: if the count of distinct ids
        inside the window exceeds ``oscillation_window``, the gate
        stays silent until re-arm. Must be a positive integer.
        Default ``5``.
    rearm_idle_sec:
        Number of seconds without any ``update()`` call required to
        fully reset the gate so a new id (including the same id as
        before) can be returned again. Must be strictly positive.
        Default ``2.0``.
    clock:
        Optional callable returning a float seconds value. Defaults
        to :func:`time.monotonic`. Must be monotonically
        non-decreasing across calls within a single gate instance.

    Raises
    ------
    ValueError
        If any of the numeric parameters is outside its allowed range
        or if ``clock`` is not callable.
    """

    def __init__(
        self,
        hold_window_sec: float = 1.0,
        min_confidence: float = 0.7,
        oscillation_window: int = 5,
        rearm_idle_sec: float = 2.0,
        clock: Optional[ClockCallable] = None,
    ) -> None:
        if hold_window_sec <= 0:
            raise ValueError(
                f"hold_window_sec must be > 0, got {hold_window_sec!r}"
            )
        if not (0.0 <= min_confidence <= 1.0):
            raise ValueError(
                f"min_confidence must be in [0.0, 1.0], got {min_confidence!r}"
            )
        if oscillation_window < 1:
            raise ValueError(
                f"oscillation_window must be >= 1, got {oscillation_window!r}"
            )
        if rearm_idle_sec <= 0:
            raise ValueError(
                f"rearm_idle_sec must be > 0, got {rearm_idle_sec!r}"
            )
        if clock is not None and not callable(clock):
            raise ValueError(
                f"clock must be callable or None, got {type(clock).__name__}"
            )

        self._hold_window_sec: float = float(hold_window_sec)
        self._min_confidence: float = float(min_confidence)
        self._oscillation_window: int = int(oscillation_window)
        self._rearm_idle_sec: float = float(rearm_idle_sec)
        self._clock: ClockCallable = clock if clock is not None else time.monotonic

        # Sliding window of (timestamp, exhibit_id) for distinct-id counting.
        # Pruned on every update so its size is bounded by the input rate
        # but never grows unbounded for a continuous stream.
        self._id_history: Deque[Tuple[float, str]] = deque()

        # Currently tracked id (one being held against the hold window).
        self._tracked_id: Optional[str] = None
        # When the tracked id was first seen (after the most recent reset).
        self._tracked_id_first_seen: Optional[float] = None
        # Whether the current tracked id has already been forwarded
        # to /sign. Reset to False on re-arm or when tracking a new id.
        self._tracked_id_forwarded: bool = False

        # Last time the gate received ANY update (for re-arm). ``None``
        # means "never updated" -- the first call always re-arms.
        self._last_update_time: Optional[float] = None

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def update(self, candidate: PointingDebugState) -> Optional[str]:
        """Submit a new candidate and return the id to forward, if any.

        Parameters
        ----------
        candidate:
            The latest :class:`PointingDebugState` published on the
            debug topic. The gate reads its ``state``, ``exhibit_id``
            and ``confidence``; the ray fields are ignored.

        Returns
        -------
        ``Optional[str]``
            The exhibit id to forward to ``/sign`` on this call, or
            ``None`` if the gate is silent. The same id is returned
            at most once per arming -- subsequent calls with the same
            id, no-result, or TF-failure states will all return
            ``None`` until the gate re-arms.
        """
        now = float(self._clock())

        # 1. Re-arm on idle: if no update for rearm_idle_sec, fully reset.
        if (
            self._last_update_time is not None
            and (now - self._last_update_time) >= self._rearm_idle_sec
        ):
            self._reset_state()
        self._last_update_time = now

        # 2. Extract a usable id from the candidate. NO_RESULT,
        #    TF_FAILURE, low-confidence CANDIDATE, and CANDIDATE with a
        #    missing/empty exhibit_id all collapse to "no usable id".
        usable_id = self._extract_usable_id(candidate)
        if usable_id is None:
            # No-result path: we do NOT republish a stale id (the
            # forwarded flag on the tracked id is preserved), we just
            # stay silent for the rest of this hold window.
            return None

        # 3. Prune id history to the current sliding window so the
        #    distinct-id count reflects only the most recent
        #    hold_window_sec.
        self._prune_history(now)

        # 4. If the id differs from the currently tracked one, decide
        #    whether to start tracking the new one or stay silent.
        if usable_id != self._tracked_id:
            # Append the new id to history first, then check whether
            # the window now contains too many distinct ids.
            self._id_history.append((now, usable_id))
            distinct_ids = {eid for _, eid in self._id_history}
            if len(distinct_ids) > self._oscillation_window:
                # Oscillation exceeded: stay silent. Drop the
                # currently tracked id (which is either stale or
                # already in the same noisy neighbourhood) and
                # refuse to fire on this or any future call until
                # the re-arm clears us. The id remains in history so
                # it continues to count against oscillation until
                # the window slides past it.
                self._tracked_id = None
                self._tracked_id_first_seen = None
                self._tracked_id_forwarded = False
                return None
            # Acceptable new id: start tracking it from this instant.
            self._tracked_id = usable_id
            self._tracked_id_first_seen = now
            self._tracked_id_forwarded = False
            return None  # Hold window has just started for this id.

        # 5. Same id as before. Check whether the hold window has
        #    filled. ``tracked_id_first_seen`` is guaranteed to be a
        #    float here because ``usable_id == self._tracked_id``
        #    implies ``self._tracked_id is not None``.
        assert self._tracked_id_first_seen is not None
        if (now - self._tracked_id_first_seen) < self._hold_window_sec:
            # Hold window not yet complete; keep filling.
            return None

        # 6. Hold window complete. Forward at most once per arming.
        if self._tracked_id_forwarded:
            return None
        self._tracked_id_forwarded = True
        return self._tracked_id

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _extract_usable_id(
        self, candidate: PointingDebugState
    ) -> Optional[str]:
        """Return a usable exhibit id from a candidate, or ``None``.

        A candidate is "usable" iff:

          * its ``state`` is :attr:`PointingDebugStateKind.CANDIDATE`,
          * its ``confidence`` is at or above :attr:`min_confidence`,
          * its ``exhibit_id`` is a non-empty string.

        Anything else (NO_RESULT, TF_FAILURE, low confidence, missing
        id) collapses to ``None`` so the caller treats it as a
        no-result update.
        """
        if candidate.state != PointingDebugStateKind.CANDIDATE.value:
            return None
        if candidate.confidence < self._min_confidence:
            return None
        eid = candidate.exhibit_id
        if not isinstance(eid, str) or not eid:
            return None
        return eid

    def _prune_history(self, now: float) -> None:
        """Drop history entries older than ``hold_window_sec``.

        Entries are kept in non-decreasing timestamp order, so a
        simple left-pop from the deque is enough.
        """
        cutoff = now - self._hold_window_sec
        while self._id_history and self._id_history[0][0] < cutoff:
            self._id_history.popleft()

    def _reset_state(self) -> None:
        """Fully clear all gate state in preparation for re-arm.

        ``_last_update_time`` is intentionally left alone: the caller
        will overwrite it on the same ``update()`` call, and leaving
        it intact means a second ``update()`` arriving one nanosecond
        later does not re-trigger the re-arm path.
        """
        self._id_history.clear()
        self._tracked_id = None
        self._tracked_id_first_seen = None
        self._tracked_id_forwarded = False

    def __repr__(self) -> str:  # pragma: no cover - debug aid
        return (
            f"StabilityGate(hold_window_sec={self._hold_window_sec}, "
            f"min_confidence={self._min_confidence}, "
            f"oscillation_window={self._oscillation_window}, "
            f"rearm_idle_sec={self._rearm_idle_sec}, "
            f"tracked_id={self._tracked_id!r}, "
            f"forwarded={self._tracked_id_forwarded})"
        )


__all__ = ["ClockCallable", "StabilityGate"]
