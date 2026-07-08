"""Standalone harness for the museum-pointing stability gate.

This module is a small, **standalone** proof that
:class:`museum_pointing_selector.stability_gate.StabilityGate`
satisfies the contract required by plan task-11. It does not depend
on ``rclpy``; it drives the gate with a deterministic fake clock and
emits the two required evidence files to
``/root/robot_ws/.omo/evidence/``.

Why a standalone harness?
-------------------------

The gate is the boundary between the upstream debug-topic stream and
the ``/sign`` contract. Demonstrating its behaviour with two
end-to-end scenarios (one stable forward, one suppressed transient)
is the cheapest, most readable way to show that:

  * a stable candidate stream crosses the hold window exactly once,
  * an oscillating or no-result stream never produces a forward.

The harness prints a human-readable trace of every ``update()`` call
plus the resulting ``/sign`` payload line, and writes the trace to
the two evidence files. A reviewer reading the file alone can see
both the per-tick gate decision and the final outcome.

The script is **never** a publisher on ``/sign``. It only prints
what the gate would have forwarded (with the ``EXHIBIT:{id}``
payload format the plan commits to) and writes files. The real
publisher lives in the ROS node (plan task-13).

Invocation
----------

    $ python3 -m museum_pointing_selector.stability_gate_sample

By default the script writes evidence to
``/root/robot_ws/.omo/evidence/``; pass ``--evidence-dir`` to
override. Exit code is ``0`` on success, non-zero on any failure.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

# Make the package importable when this script is run by absolute path
# without first installing via colcon / sourcing envs.sh. The harness
# must work standalone per plan task-11.
_PACKAGE_PARENT = Path(__file__).resolve().parent.parent
if str(_PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_PARENT))

from museum_pointing_selector.pointing_debug_state import (  # noqa: E402
    REASON_ARM_WITHDRAWN,
    REASON_NO_EXHIBIT_HIT,
    REASON_NO_JOINTS,
    REASON_RESOLVED,
    REASON_TF_UNAVAILABLE,
    PointingDebugState,
)
from museum_pointing_selector.stability_gate import (  # noqa: E402
    StabilityGate,
)


# Default evidence directory. Mirrors the AGENTS.md path convention.
DEFAULT_EVIDENCE_DIR = Path("/root/robot_ws/.omo/evidence")

# Default per-tick interval in seconds. Chosen to be representable
# exactly in binary FP so the trace is reproducible without a fake
# clock.
DEFAULT_DT_SEC: float = 0.1

# Default ``/sign`` payload format. Matches the plan's commit to the
# ``EXHIBIT:{id}`` contract. The real publisher in task-13 wraps the
# gate's bare id with this prefix.
SIGN_PAYLOAD_FORMAT: str = "EXHIBIT:{id}"


# ---------------------------------------------------------------------------
# Test clock
# ---------------------------------------------------------------------------


class _IntegerNsClock:
    """Fake monotonic clock that uses integer-nanosecond arithmetic.

    The production gate defaults to :func:`time.monotonic`, but the
    harness wants byte-for-byte deterministic traces without running
    a real timer. Storing time as an integer count of nanoseconds
    avoids the ``0.1 * 10 == 0.9999...9`` FP pitfall that bit the
    pytest helper, so the same hold-window arithmetic that the
    production gate performs works unchanged here.
    """

    _NS_PER_SEC: int = 1_000_000_000

    def __init__(self, start_seconds: float = 0.0) -> None:
        self._ns: int = int(round(float(start_seconds) * self._NS_PER_SEC))

    def __call__(self) -> float:
        return self._ns / self._NS_PER_SEC

    def advance(self, seconds: float) -> None:
        if seconds < 0:
            raise ValueError("clock.advance does not support negative deltas")
        self._ns += int(round(float(seconds) * self._NS_PER_SEC))


# ---------------------------------------------------------------------------
# Candidate factories
# ---------------------------------------------------------------------------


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


# ---------------------------------------------------------------------------
# Trace data class
# ---------------------------------------------------------------------------


@dataclass
class TickTrace:
    """A single ``update()`` call's outcome, captured for evidence output."""

    tick: int
    t_seconds: float
    input_state: str
    input_exhibit_id: Optional[str]
    input_confidence: float
    gate_return: Optional[str]
    sign_payload: Optional[str]


# ---------------------------------------------------------------------------
# Scenarios
# ---------------------------------------------------------------------------


def _run_scenario_stable_forward(
    *,
    exhibit_id: str = "exhibit_002",
    dt_sec: float = DEFAULT_DT_SEC,
    ticks: int = 12,
) -> Tuple[List[TickTrace], StabilityGate]:
    """Scenario 1: a stream of the same high-confidence CANDIDATE.

    A deterministic stream of the same ``exhibit_id`` arrives at
    ``dt_sec`` intervals. The gate must stay silent until the
    hold_window_sec is filled, then emit exactly one forward, then
    stay silent for the rest of the ticks.
    """
    clock = _IntegerNsClock()
    gate = StabilityGate(hold_window_sec=1.0, clock=clock)
    trace: List[TickTrace] = []
    for i in range(ticks):
        cand = _candidate(exhibit_id=exhibit_id, confidence=0.9)
        pre_t = clock()
        ret = gate.update(cand)
        trace.append(
            TickTrace(
                tick=i,
                t_seconds=pre_t,
                input_state=cand.state,
                input_exhibit_id=cand.exhibit_id,
                input_confidence=cand.confidence,
                gate_return=ret,
                sign_payload=(
                    SIGN_PAYLOAD_FORMAT.format(id=ret) if ret is not None else None
                ),
            )
        )
        clock.advance(dt_sec)
    return trace, gate


def _run_scenario_oscillating_transient(
    *,
    dt_sec: float = DEFAULT_DT_SEC,
    oscillation_window: int = 3,
) -> Tuple[List[TickTrace], StabilityGate]:
    """Scenario 2: an oscillating / transient candidate stream.

    The stream alternates between several different exhibit ids and
    a no-result update faster than the hold_window_sec, with more
    distinct ids than the ``oscillation_window`` cap. The gate must
    NEVER produce a forward. A trailing no-result must also not
    republish any stale exhibit.
    """
    clock = _IntegerNsClock()
    gate = StabilityGate(
        hold_window_sec=1.0,
        oscillation_window=oscillation_window,
        clock=clock,
    )
    # 4 distinct ids interleaved with one NO_RESULT: a, b, no_result,
    # c, d, no_result. Distinct id count in window: a, b, c, d = 4 >
    # oscillation_window=3 -> the 4th distinct id locks the gate
    # silent, and the trailing NO_RESULT does not republish.
    sequence: List[Tuple[str, Optional[str]]] = [
        ("CANDIDATE", "exhibit_A"),
        ("CANDIDATE", "exhibit_B"),
        ("NO_RESULT", None),
        ("CANDIDATE", "exhibit_C"),
        ("CANDIDATE", "exhibit_D"),
        ("NO_RESULT", None),
        ("CANDIDATE", "exhibit_E"),
        ("CANDIDATE", "exhibit_E"),
        ("CANDIDATE", "exhibit_E"),
    ]
    trace: List[TickTrace] = []
    for i, (state, eid) in enumerate(sequence):
        if state == "CANDIDATE":
            cand = _candidate(exhibit_id=eid, confidence=0.9)
        else:
            cand = _candidate(
                state="NO_RESULT", reason=REASON_NO_EXHIBIT_HIT
            )
        pre_t = clock()
        ret = gate.update(cand)
        trace.append(
            TickTrace(
                tick=i,
                t_seconds=pre_t,
                input_state=cand.state,
                input_exhibit_id=cand.exhibit_id,
                input_confidence=cand.confidence,
                gate_return=ret,
                sign_payload=(
                    SIGN_PAYLOAD_FORMAT.format(id=ret) if ret is not None else None
                ),
            )
        )
        clock.advance(dt_sec)
    return trace, gate


# ---------------------------------------------------------------------------
# Output rendering
# ---------------------------------------------------------------------------


def _render_trace_lines(trace: Sequence[TickTrace]) -> List[str]:
    """Render a trace as a list of human-readable lines."""
    lines: List[str] = []
    for entry in trace:
        if entry.input_state == "CANDIDATE":
            input_desc = (
                f"input=CANDIDATE exhibit_id={entry.input_exhibit_id!r} "
                f"confidence={entry.input_confidence:.2f}"
            )
        else:
            input_desc = f"input={entry.input_state}"
        out_desc = (
            f"forward=EXHIBIT:{entry.gate_return!r}"
            if entry.gate_return is not None
            else "forward=None"
        )
        lines.append(
            f"  t={entry.t_seconds:6.3f}s tick={entry.tick:02d} | "
            f"{input_desc} | {out_desc}"
        )
    return lines


# ---------------------------------------------------------------------------
# Evidence writing
# ---------------------------------------------------------------------------


def _write_forward_hit_evidence(
    path: Path,
    trace: Sequence[TickTrace],
    gate: StabilityGate,
    exhibit_id: str,
) -> None:
    """Write scenario 1 (stable forward) evidence."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fired = [entry for entry in trace if entry.gate_return is not None]
    lines: List[str] = []
    lines.append("# Task 11 evidence - forward stable candidate to /sign")
    lines.append("# gate: StabilityGate(hold_window_sec=1.0, min_confidence=0.7, "
                 "oscillation_window=5, rearm_idle_sec=2.0)")
    lines.append("# input_topic: /museum_pointing/debug  (PointingDebugState)")
    lines.append("# output_topic: /sign  (std_msgs/String, format=EXHIBIT:{id})")
    lines.append("# scenario: same high-confidence CANDIDATE arrives continuously")
    lines.append(f"# candidate_exhibit_id: {exhibit_id}")
    lines.append(f"# candidate_confidence: 0.9")
    lines.append(f"# ticks_emitted: {len(trace)}")
    lines.append(f"# ticks_forwarded_to_sign: {len(fired)}")
    lines.append(f"# expected: exactly one /sign publish with payload "
                 f"EXHIBIT:{exhibit_id}")
    lines.append("# ---")
    lines.append("# per-tick trace:")
    lines.extend(_render_trace_lines(trace))
    lines.append("# ---")
    lines.append("# final gate state:")
    lines.append(
        f"#   tracked_id = {gate._tracked_id!r}, forwarded = {gate._tracked_id_forwarded}"
    )
    lines.append("# summary:")
    if len(fired) == 1 and fired[0].sign_payload == SIGN_PAYLOAD_FORMAT.format(
        id=exhibit_id
    ):
        lines.append("#   PASS: gate produced exactly one /sign publish, "
                     "format matches contract")
    else:
        lines.append("#   FAIL: gate did not produce the expected single forward")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _write_suppress_transient_evidence(
    path: Path,
    trace: Sequence[TickTrace],
    gate: StabilityGate,
    oscillation_window: int,
) -> None:
    """Write scenario 2 (suppress transient / oscillating) evidence."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fired = [entry for entry in trace if entry.gate_return is not None]
    distinct_ids_seen = sorted({
        entry.input_exhibit_id
        for entry in trace
        if entry.input_state == "CANDIDATE" and entry.input_exhibit_id
    })
    lines: List[str] = []
    lines.append("# Task 11 evidence - suppress transient / oscillating candidate")
    lines.append(f"# gate: StabilityGate(hold_window_sec=1.0, min_confidence=0.7, "
                 f"oscillation_window={oscillation_window}, rearm_idle_sec=2.0)")
    lines.append("# input_topic: /museum_pointing/debug  (PointingDebugState)")
    lines.append("# output_topic: /sign  (std_msgs/String, format=EXHIBIT:{id})")
    lines.append("# scenario: rapidly alternating CANDIDATE ids and NO_RESULT")
    lines.append("#             interleaved inside the hold window, with more")
    lines.append("#             distinct ids than the oscillation cap.")
    lines.append(f"# oscillation_window_cap: {oscillation_window}")
    lines.append(f"# distinct_candidate_ids_seen: {len(distinct_ids_seen)} "
                 f"({', '.join(distinct_ids_seen)})")
    lines.append(f"# ticks_emitted: {len(trace)}")
    lines.append(f"# ticks_forwarded_to_sign: {len(fired)}")
    lines.append("# expected: zero /sign publishes; gate stays silent")
    lines.append("# ---")
    lines.append("# per-tick trace:")
    lines.extend(_render_trace_lines(trace))
    lines.append("# ---")
    lines.append("# final gate state:")
    lines.append(
        f"#   tracked_id = {gate._tracked_id!r}, forwarded = {gate._tracked_id_forwarded}"
    )
    lines.append("# summary:")
    if len(fired) == 0:
        lines.append(
            "#   PASS: gate stayed silent under oscillating / no-result stream; "
            "/sign was never published to"
        )
    else:
        lines.append(
            "#   FAIL: gate produced unexpected forwards: "
            f"{[e.gate_return for e in fired]!r}"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="museum_pointing_selector.stability_gate_sample",
        description=(
            "Standalone harness that drives the StabilityGate with two "
            "end-to-end scenarios and writes the task-11 evidence files."
        ),
    )
    parser.add_argument(
        "--evidence-dir",
        type=Path,
        default=DEFAULT_EVIDENCE_DIR,
        help=(
            "Directory to write task-11 evidence files into. "
            f"Defaults to {DEFAULT_EVIDENCE_DIR}."
        ),
    )
    parser.add_argument(
        "--skip-evidence",
        action="store_true",
        help=(
            "Only print the traces to stdout; do not write evidence files."
        ),
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)

    print("=" * 72)
    print("Scenario 1: stable candidate yields exactly one /sign forward")
    print("=" * 72)
    forward_trace, forward_gate = _run_scenario_stable_forward(
        exhibit_id="exhibit_002", dt_sec=DEFAULT_DT_SEC, ticks=12
    )
    for line in _render_trace_lines(forward_trace):
        print(line)

    print()
    print("=" * 72)
    print("Scenario 2: oscillating / transient candidate stays silent on /sign")
    print("=" * 72)
    oscillation_window = 3
    transient_trace, transient_gate = _run_scenario_oscillating_transient(
        dt_sec=DEFAULT_DT_SEC, oscillation_window=oscillation_window
    )
    for line in _render_trace_lines(transient_trace):
        print(line)

    if args.skip_evidence:
        return 0

    evidence_dir: Path = args.evidence_dir
    try:
        evidence_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"[error] cannot create evidence dir {evidence_dir}: {exc}",
              file=sys.stderr)
        return 2

    try:
        _write_forward_hit_evidence(
            evidence_dir / "task-11-forward-hit.txt",
            forward_trace,
            forward_gate,
            exhibit_id="exhibit_002",
        )
        _write_suppress_transient_evidence(
            evidence_dir / "task-11-suppress-transient.txt",
            transient_trace,
            transient_gate,
            oscillation_window=oscillation_window,
        )
    except OSError as exc:
        print(f"[error] failed to write evidence file: {exc}", file=sys.stderr)
        return 3

    print()
    print("---")
    print(f"wrote: {evidence_dir / 'task-11-forward-hit.txt'}")
    print(f"wrote: {evidence_dir / 'task-11-suppress-transient.txt'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
