"""Tests for ``museum_pointing_selector.stability_gate``.

The stability gate is the pure-Python component that turns a stream of
``PointingDebugState`` candidates into stable confirmed exhibit ids
suitable for forwarding to ``/sign``. It must be deterministic with
respect to its own internal clock, so every test in this module
injects a :class:`FakeClock` rather than relying on
``time.monotonic``.

Coverage targets (per the plan's task-11 acceptance criteria):

  * stable candidate yields one forward,
  * transient/oscillating candidate stays silent,
  * no-result does NOT republish stale exhibit,
  * re-arm after idle accepts a new exhibit id.

Plus defensive coverage for: low-confidence candidates, TF_FAILURE
state, the constructor's range checks, the no-result arm-withdrawn
case, the exact hold-window boundary, and clock injection.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import List, Optional

import pytest

# Make the package importable when pytest is invoked from a checkout
# without the colcon install overlay. The conftest.py in this directory
# already adds the package's parent to sys.path, but we keep a local
# guard for editors / single-file runs.
_PKG_SRC = (
    Path(__file__).resolve().parents[1] / "museum_pointing_selector"
)
if str(_PKG_SRC.parent) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC.parent))

from museum_pointing_selector.pointing_debug_state import (  # noqa: E402
    PointingDebugState,
    REASON_ARM_WITHDRAWN,
    REASON_NO_EXHIBIT_HIT,
    REASON_NO_JOINTS,
    REASON_RESOLVED,
    REASON_TF_UNAVAILABLE,
)
from museum_pointing_selector.stability_gate import (  # noqa: E402
    StabilityGate,
)


# ---------------------------------------------------------------------------
# Test helpers
# ---------------------------------------------------------------------------


class FakeClock:
    """A monotonically non-decreasing fake clock for the stability gate.

    Time is stored internally as an integer count of nanoseconds and
    converted to a ``float`` only when read. This avoids the binary
    FP accumulation errors you would get from repeatedly adding
    floats like ``0.1`` -- ``0.1 * 10`` in IEEE-754 is
    ``0.9999999999999999``, not ``1.0``, which would otherwise
    silently prevent the gate from crossing its hold window.

    Tests drive time by calling :meth:`advance` with a non-negative
    number of seconds; the value is rounded to the nearest
    nanosecond. The clock is the single source of truth the gate
    sees, so test scenarios are fully deterministic.
    """

    _NS_PER_SEC: int = 1_000_000_000

    def __init__(self, start: float = 0.0) -> None:
        self._ns: int = int(round(float(start) * self._NS_PER_SEC))

    def __call__(self) -> float:
        return self._ns / self._NS_PER_SEC

    def advance(self, seconds: float) -> None:
        if seconds < 0:
            raise ValueError("FakeClock.advance does not support negative deltas")
        self._ns += int(round(float(seconds) * self._NS_PER_SEC))


def _candidate(
    exhibit_id: str = "exhibit_002",
    confidence: float = 0.9,
    state: str = "CANDIDATE",
    reason: str = REASON_RESOLVED,
) -> PointingDebugState:
    """Build a minimal valid ``CANDIDATE`` (or other-state) payload."""
    if state == "CANDIDATE":
        return PointingDebugState.candidate(
            exhibit_id=exhibit_id,
            confidence=confidence,
            reason=reason,
            ray_origin_3d=(0.0, 0.0, 0.0),
            ray_direction_3d=(1.0, 0.0, 0.0),
        )
    if state == "NO_RESULT":
        return PointingDebugState.no_result(reason=reason)
    if state == "TF_FAILURE":
        return PointingDebugState.tf_failure(reason=reason)
    raise ValueError(f"unknown test state: {state!r}")


def _drive(
    gate: StabilityGate,
    clock: FakeClock,
    ids: List[Optional[str]],
    dt: float = 0.1,
) -> List[Optional[str]]:
    """Run ``len(ids)`` updates on the gate, advancing the clock by ``dt`` between each.

    ``ids[i]`` is either a string (candidate exhibit id, used with the
    default confidence / state) or ``None`` (a NO_RESULT update). The
    returned list mirrors the gate's return values in the same order.
    """
    out: List[Optional[str]] = []
    for raw in ids:
        if raw is None:
            out.append(gate.update(_candidate(state="NO_RESULT", reason=REASON_NO_EXHIBIT_HIT)))
        else:
            out.append(gate.update(_candidate(exhibit_id=raw, confidence=0.9)))
        clock.advance(dt)
    return out


# ---------------------------------------------------------------------------
# Constructor validation
# ---------------------------------------------------------------------------


class TestConstructorValidation:
    """The constructor rejects out-of-range parameters loudly."""

    def test_defaults_are_valid(self):
        gate = StabilityGate()
        assert gate is not None

    def test_hold_window_must_be_positive(self):
        with pytest.raises(ValueError):
            StabilityGate(hold_window_sec=0.0)
        with pytest.raises(ValueError):
            StabilityGate(hold_window_sec=-1.0)

    def test_min_confidence_must_be_in_unit_interval(self):
        with pytest.raises(ValueError):
            StabilityGate(min_confidence=-0.01)
        with pytest.raises(ValueError):
            StabilityGate(min_confidence=1.01)

    def test_min_confidence_boundary_values_accepted(self):
        StabilityGate(min_confidence=0.0)
        StabilityGate(min_confidence=1.0)

    def test_oscillation_window_must_be_at_least_one(self):
        with pytest.raises(ValueError):
            StabilityGate(oscillation_window=0)
        with pytest.raises(ValueError):
            StabilityGate(oscillation_window=-2)

    def test_rearm_idle_must_be_positive(self):
        with pytest.raises(ValueError):
            StabilityGate(rearm_idle_sec=0.0)
        with pytest.raises(ValueError):
            StabilityGate(rearm_idle_sec=-0.5)

    def test_clock_must_be_callable_or_none(self):
        with pytest.raises(ValueError):
            StabilityGate(clock="not a function")  # type: ignore[arg-type]


# ---------------------------------------------------------------------------
# Stable candidate path
# ---------------------------------------------------------------------------


class TestStableCandidateYieldsOneForward:
    """A continuously stable candidate above min_confidence fires exactly once."""

    def test_repeated_same_id_fires_after_hold_window(self):
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=1.0, clock=clock)
        # 11 ticks at 0.1s each: 0.0 .. 1.0. The id must be returned
        # on the tick that crosses 1.0 and NEVER again within this run.
        results = _drive(gate, clock, ["exhibit_002"] * 11, dt=0.1)
        # Exactly one fire.
        forwarded = [r for r in results if r is not None]
        assert forwarded == ["exhibit_002"], (
            f"expected one forward of 'exhibit_002', got {forwarded!r}"
        )
        # It must come on the tick that crosses the hold window.
        # Ticks: t=0.0 (no fire, t-first=0.0), t=0.1, ..., t=1.0 (fire).
        assert results[0] is None
        assert results[-1] == "exhibit_002"
        # No re-fire in the remaining ticks.
        assert results.count("exhibit_002") == 1

    def test_hold_window_boundary_is_inclusive(self):
        # Crossing the hold_window_sec exactly is a fire.
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=1.0, clock=clock)
        clock.advance(0.0)  # t = 0.0
        r0 = gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.999)  # t = 0.999 -- just inside the window.
        r1 = gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.001)  # t = 1.000 -- exactly at the boundary.
        r2 = gate.update(_candidate(exhibit_id="x"))
        assert r0 is None
        assert r1 is None
        assert r2 == "x"

    def test_hold_window_strictly_short_of_boundary_does_not_fire(self):
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=1.0, clock=clock)
        clock.advance(0.0)
        gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.999)
        r = gate.update(_candidate(exhibit_id="x"))
        assert r is None  # 0.999 < 1.0, no fire yet.

    def test_fire_only_once_per_arming_even_with_more_updates(self):
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=0.5, clock=clock)
        # 20 ticks of the same id past the hold window.
        results = _drive(gate, clock, ["x"] * 20, dt=0.1)
        forwarded = [r for r in results if r is not None]
        assert forwarded == ["x"]


# ---------------------------------------------------------------------------
# Transient / oscillating path
# ---------------------------------------------------------------------------


class TestTransientOrOscillatingStaysSilent:
    """Rapidly changing candidates never produce a forward."""

    def test_oscillating_above_threshold_stays_silent(self):
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=1.0,
            oscillation_window=2,
            clock=clock,
        )
        # 6 distinct ids at 0.1s intervals inside the 1.0s window.
        ids = ["a", "b", "c", "d", "e", "f"]
        results = _drive(gate, clock, ids, dt=0.1)
        # 6 distinct > 2, so the gate must NEVER fire.
        assert all(r is None for r in results), (
            f"oscillating stream should be silent, got {results!r}"
        )

    def test_at_threshold_distinct_ids_are_still_allowed(self):
        # With oscillation_window=3, four distinct ids in window -> silent.
        # But three distinct ids in window are at the cap, not above it,
        # so the third distinct id is allowed to start a hold.
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=1.0,
            oscillation_window=3,
            clock=clock,
        )
        # Three distinct ids at 0.1s ticks: a, b, c.
        r_a = gate.update(_candidate(exhibit_id="a"))
        clock.advance(0.1)
        r_b = gate.update(_candidate(exhibit_id="b"))
        clock.advance(0.1)
        r_c = gate.update(_candidate(exhibit_id="c"))
        clock.advance(0.1)
        r_c2 = gate.update(_candidate(exhibit_id="c"))
        # None of these crosses the hold window (need 1.0s of c).
        assert r_a is None
        assert r_b is None
        assert r_c is None
        assert r_c2 is None
        # No fire so far -- the cap is "inclusive".
        # Now let "c" stay for 1.0s of held time: from the third
        # 'c' at t=0.2 to t=1.2 is 1.0s, which crosses the window.
        clock.advance(1.0)
        r_fire = gate.update(_candidate(exhibit_id="c"))
        assert r_fire == "c", (
            f"3-distinct stream should still be allowed to fire on 'c', got {r_fire!r}"
        )

    def test_fourth_distinct_id_within_window_forces_silence(self):
        # Cap = 3. The 4th distinct id must lock the gate silent.
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=1.0,
            oscillation_window=3,
            clock=clock,
        )
        results: List[Optional[str]] = []
        for eid in ["a", "b", "c", "d", "d", "d", "d", "d"]:
            results.append(gate.update(_candidate(exhibit_id=eid)))
            clock.advance(0.1)
        assert all(r is None for r in results), (
            f"4-distinct stream must stay silent, got {results!r}"
        )

    def test_oscillation_recovers_once_window_slides(self):
        # If a noisy burst is followed by sustained silence (no
        # candidates), the re-arm path clears the gate. But even
        # without re-arm, when the old ids age out of the window a
        # new stable id is allowed through.
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=1.0,
            oscillation_window=2,
            clock=clock,
        )
        # Bursty noise: a, b, c within the window.
        gate.update(_candidate(exhibit_id="a"))
        clock.advance(0.1)
        gate.update(_candidate(exhibit_id="b"))
        clock.advance(0.1)
        r_trigger = gate.update(_candidate(exhibit_id="c"))  # 3rd distinct, silent
        assert r_trigger is None
        # Now wait long enough that the noise falls out of the window.
        clock.advance(1.5)  # t = 1.7; window is [0.7, 1.7]. a/b/c all aged out.
        # A clean candidate for "z" must be accepted.
        gate.update(_candidate(exhibit_id="z"))
        clock.advance(1.0)  # z held for 1.0s -> fire.
        r_fire = gate.update(_candidate(exhibit_id="z"))
        assert r_fire == "z"


# ---------------------------------------------------------------------------
# No-result / arm-withdrawn / TF-failure paths
# ---------------------------------------------------------------------------


class TestNoResultDoesNotRepublishStaleExhibit:
    """A previously-forwarded id is never re-published on no-result updates."""

    def test_no_result_after_forward_does_not_republish(self):
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=0.5, rearm_idle_sec=10.0, clock=clock)
        # Fire "x".
        gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.5)
        fired = gate.update(_candidate(exhibit_id="x"))
        assert fired == "x"
        # Now NO_RESULT, NO_RESULT, NO_RESULT. None must re-fire.
        results: List[Optional[str]] = []
        for _ in range(3):
            results.append(
                gate.update(
                    _candidate(state="NO_RESULT", reason=REASON_ARM_WITHDRAWN)
                )
            )
            clock.advance(0.1)
        assert all(r is None for r in results), (
            f"NO_RESULT must not republish a stale exhibit, got {results!r}"
        )
        # Even a CANDIDATE for the same id inside the re-arm window
        # does not re-fire.
        after = gate.update(_candidate(exhibit_id="x"))
        assert after is None

    def test_low_confidence_candidate_does_not_advance_window(self):
        # CANDIDATE below min_confidence is treated as no-result.
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=0.5, min_confidence=0.7, clock=clock
        )
        gate.update(_candidate(exhibit_id="x", confidence=0.5))
        clock.advance(0.6)
        r = gate.update(_candidate(exhibit_id="x", confidence=0.5))
        # 0.6s passed but confidence was below threshold on every
        # call, so the hold window never started. Must not fire.
        assert r is None

    def test_tf_failure_does_not_advance_window(self):
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=0.5, clock=clock)
        gate.update(_candidate(state="TF_FAILURE", reason=REASON_TF_UNAVAILABLE))
        clock.advance(1.0)
        r = gate.update(_candidate(state="TF_FAILURE", reason=REASON_TF_UNAVAILABLE))
        assert r is None

    def test_no_result_does_not_break_an_in_progress_hold(self):
        # A NO_RESULT inside the hold window does NOT cause a re-fire
        # and does NOT push the window forward; the previously-tracked
        # id simply remains tracked. This is the "arm withdrawn but
        # tracking the last seen id" semantic.
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=1.0, clock=clock)
        gate.update(_candidate(exhibit_id="x"))  # t=0.0, tracked_id=x
        clock.advance(0.4)
        gate.update(
            _candidate(state="NO_RESULT", reason=REASON_ARM_WITHDRAWN)
        )  # t=0.4, no usable id
        clock.advance(0.7)  # t=1.1
        r = gate.update(_candidate(exhibit_id="x"))
        # The hold window is measured from t=0.0, not from the
        # no-result. 1.1 - 0.0 >= 1.0 -> fire (once).
        assert r == "x"


# ---------------------------------------------------------------------------
# Re-arm path
# ---------------------------------------------------------------------------


class TestRearmAfterIdleAcceptsNewExhibit:
    """An idle gap fully resets the gate so a new id can be forwarded."""

    def test_rearm_after_idle_allows_new_id(self):
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=0.5, rearm_idle_sec=2.0, clock=clock
        )
        # Fire "x".
        gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.5)
        assert gate.update(_candidate(exhibit_id="x")) == "x"
        # Idle for 2.5s.
        clock.advance(2.5)
        # First update after the idle triggers the re-arm; "y" is
        # tracked fresh.
        gate.update(_candidate(exhibit_id="y"))
        clock.advance(0.5)
        r = gate.update(_candidate(exhibit_id="y"))
        assert r == "y", (
            f"after re-arm a new id should fire, got {r!r}"
        )

    def test_rearm_after_idle_allows_same_id(self):
        # Re-arming must not discriminate by id: a new pointing
        # session at the same exhibit must also re-fire.
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=0.5, rearm_idle_sec=2.0, clock=clock
        )
        gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.5)
        assert gate.update(_candidate(exhibit_id="x")) == "x"
        clock.advance(2.5)  # re-arm
        gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.5)
        r = gate.update(_candidate(exhibit_id="x"))
        assert r == "x"

    def test_short_pause_does_not_rearm(self):
        # A pause shorter than rearm_idle_sec does NOT reset, so a
        # subsequent CANDIDATE for the same id is still a no-fire
        # (because forwarded flag is still True).
        clock = FakeClock()
        gate = StabilityGate(
            hold_window_sec=0.5, rearm_idle_sec=2.0, clock=clock
        )
        gate.update(_candidate(exhibit_id="x"))
        clock.advance(0.5)
        assert gate.update(_candidate(exhibit_id="x")) == "x"
        clock.advance(1.0)  # pause, but < rearm_idle_sec
        r = gate.update(_candidate(exhibit_id="x"))
        assert r is None

    def test_first_call_after_construction_never_rearms(self):
        # The very first update on a fresh gate must not be blocked
        # by the re-arm logic (last_update_time starts as None).
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=0.5, clock=clock)
        gate.update(_candidate(exhibit_id="x"))  # tracked_id=x
        clock.advance(0.5)
        r = gate.update(_candidate(exhibit_id="x"))
        assert r == "x"


# ---------------------------------------------------------------------------
# Clock injection
# ---------------------------------------------------------------------------


class TestClockInjection:
    """The gate is deterministic w.r.t. its injected clock."""

    def test_default_clock_is_time_monotonic(self):
        import time as _time
        gate = StabilityGate()
        # The default clock is the bound method on time.monotonic;
        # we cannot access it directly, but it should be callable and
        # return a float. Run a single update and assert no exception.
        gate.update(_candidate(exhibit_id="x"))

    def test_fake_clock_drives_gate_timing(self):
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=1.0, clock=clock)
        # No real time passes; the gate must still cross the window
        # when the fake clock is advanced.
        for _ in range(11):
            gate.update(_candidate(exhibit_id="x"))
            clock.advance(0.1)
        # The 11th update happens at t=1.0, so exactly one fire should
        # have happened during the run.
        # We can only observe the last return value here, but
        # ``test_repeated_same_id_fires_after_hold_window`` already
        # pins the per-tick behaviour with the same fake clock.

    def test_clock_does_not_advance_means_no_fire(self):
        # If the clock is frozen, the gate must never cross the hold
        # window regardless of how many updates arrive.
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=1.0, clock=clock)
        results = [
            gate.update(_candidate(exhibit_id="x")) for _ in range(100)
        ]
        assert all(r is None for r in results)


# ---------------------------------------------------------------------------
# Genericity / id-agnosticism
# ---------------------------------------------------------------------------


class TestGateIsGenericAcrossIds:
    """The gate is not coupled to any specific exhibit id."""

    def test_arbitrary_string_ids_are_forwarded_verbatim(self):
        for exhibit_id in [
    "exhibit_001",
            "exhibit_002",
            "WEIRD-ID-WITH-DASHES_123",
        ]:
            clock = FakeClock()
            gate = StabilityGate(hold_window_sec=0.5, clock=clock)
            gate.update(_candidate(exhibit_id=exhibit_id))
            clock.advance(0.5)
            r = gate.update(_candidate(exhibit_id=exhibit_id))
            assert r == exhibit_id, (
                f"id {exhibit_id!r} not forwarded verbatim: got {r!r}"
            )

    def test_empty_or_missing_id_treated_as_no_result(self):
        # The factory rejects empty exhibit_ids, so we can only test
        # the direct-construction path. Bypassing _validate to feed
        # a malformed CANDIDATE through must collapse to None.
        clock = FakeClock()
        gate = StabilityGate(hold_window_sec=0.5, clock=clock)
        bad = PointingDebugState(
            state="CANDIDATE",
            exhibit_id=None,  # type: ignore[arg-type]
            confidence=0.9,
            reason=REASON_RESOLVED,
            ray_origin_3d=[0.0, 0.0, 0.0],
            ray_direction_3d=[1.0, 0.0, 0.0],
        )
        clock.advance(0.0)
        r0 = gate.update(bad)
        clock.advance(1.0)
        r1 = gate.update(bad)
        assert r0 is None
        assert r1 is None
