"""Standalone harness for the ``/museum_pointing/debug`` payload.

This module is a small, **standalone** proof that
:class:`museum_pointing_selector.pointing_debug_state.PointingDebugState`
satisfies the schema required by plan task-7. It does not depend on
``rclpy``; it constructs one debug payload of each kind, prints the
JSON body that would be carried on ``std_msgs/String.data``, and
writes the two required evidence files to
``/root/robot_ws/.omo/evidence/``.

Why a standalone harness?
-------------------------

The data-shape contract is the load-bearing part of task-7, and it is
the part most likely to be read in code review. Publishing one
example of every state is a quick, deterministic way to demonstrate
the contract is consistent and that:

  * ``CANDIDATE`` carries ``exhibit_id``, a clamped confidence, and
    the pointing-ray origin/direction,
  * ``NO_RESULT`` carries only ``state``, ``reason``, ``frame_id`` and
    a zero confidence (no candidate, no ray),
  * ``TF_FAILURE`` is indistinguishable from a publishability
    perspective but the state name and reason code make the failure
    mode obvious in any subscriber log.

Invocation
----------

    $ python3 -m museum_pointing_selector.publish_debug_sample

By default the script writes evidence to
``/root/robot_ws/.omo/evidence/``; pass ``--evidence-dir`` to
override. Exit code is ``0`` on success, non-zero on any failure
(validation error, IO error, etc.).

The script is **never** a publisher on ``/sign``. It only prints
debug-topic JSON and writes files.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

# Make the package importable when this script is run by absolute path
# (e.g. ``python3 .../publish_debug_sample.py``) without first
# installing via colcon / sourcing envs.sh. The harness must work
# standalone per plan task-7. When the package is already on
# ``sys.path`` (e.g. after ``colcon build``), the bootstrap is a
# no-op.
_PACKAGE_PARENT = Path(__file__).resolve().parent.parent
if str(_PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_PARENT))

# Importing the dataclass from the same package is intentional: this
# is the data-shape proof, so the script must use the production
# definition rather than a copy.
from museum_pointing_selector.pointing_debug_state import (  # noqa: E402
    DEFAULT_DEBUG_TOPIC,
    DEFAULT_FRAME_ID,
    REASON_ARM_WITHDRAWN,
    REASON_NO_EXHIBIT_HIT,
    REASON_NO_JOINTS,
    REASON_RESOLVED,
    REASON_TF_UNAVAILABLE,
    PointingDebugState,
    PointingDebugStateKind,
)


# Default evidence directory. Mirrors the AGENTS.md path convention.
DEFAULT_EVIDENCE_DIR = Path("/root/robot_ws/.omo/evidence")


def _build_sample_states() -> List[PointingDebugState]:
    """Construct one debug payload per mutually exclusive state.

    The values are deterministic and exercise every required field:

      * The CANDIDATE case uses a real exhibit id from
        ``config/semantic_map.yaml`` and an explicit 3-vector
        pointing ray.
      * The NO_RESULT case uses the ``no_exhibit_hit`` reason, which
        is the operator-visible "ray missed every annotated exhibit"
        scenario. The arm-withdrawn/no-joints variants are also
        covered by the ``_build_extra_no_result_states`` helper below
        so the harness demonstrates all three canonical reasons.
      * The TF_FAILURE case uses the canonical ``tf_unavailable``
        reason. The ``frame_id`` is still ``"map"`` because that is
        the frame the resolver was trying to express the ray in.
    """
    states: List[PointingDebugState] = []

    # 1) CANDIDATE — deterministic, frozen header_stamp for reproducibility.
    states.append(
        PointingDebugState.candidate(
            exhibit_id="exhibit_002",
            confidence=0.87,
            reason=REASON_RESOLVED,
            ray_origin_3d=(1.25, -0.40, 1.60),
            ray_direction_3d=(0.10, 0.05, 0.99),
            frame_id=DEFAULT_FRAME_ID,
            header_stamp=1_700_000_000.0,
        )
    )

    # 2) NO_RESULT — the canonical "ray missed every exhibit" case.
    states.append(
        PointingDebugState.no_result(
            reason=REASON_NO_EXHIBIT_HIT,
            frame_id=DEFAULT_FRAME_ID,
            header_stamp=1_700_000_000.5,
        )
    )

    # 3) TF_FAILURE — the map -> camera_link transform is unavailable.
    states.append(
        PointingDebugState.tf_failure(
            reason=REASON_TF_UNAVAILABLE,
            frame_id=DEFAULT_FRAME_ID,
            header_stamp=1_700_000_001.0,
        )
    )

    return states


def _build_extra_no_result_states() -> List[PointingDebugState]:
    """Two extra NO_RESULT variants that cover the remaining reason codes.

    The plan explicitly calls out ``arm_withdrawn`` and ``no_joints``
    as failure reasons; emitting both here keeps the harness a single
    source of truth for the full reason-code vocabulary.
    """
    return [
        PointingDebugState.no_result(
            reason=REASON_ARM_WITHDRAWN,
            frame_id=DEFAULT_FRAME_ID,
            header_stamp=1_700_000_001.5,
        ),
        PointingDebugState.no_result(
            reason=REASON_NO_JOINTS,
            frame_id=DEFAULT_FRAME_ID,
            header_stamp=1_700_000_002.0,
        ),
    ]


def _emit_to_stdout(states: Sequence[PointingDebugState]) -> None:
    """Print one JSON line per state, prefixed with the state kind.

    The format is intentionally easy to grep:

        CANDIDATE: {"state":"CANDIDATE", ...}
        NO_RESULT: {"state":"NO_RESULT", ...}
        TF_FAILURE: {"state":"TF_FAILURE", ...}
    """
    print(f"debug_topic: {DEFAULT_DEBUG_TOPIC}")
    print(f"topic_type: std_msgs/String")
    print("---")
    for state in states:
        print(f"{state.state}: {state.to_json()}")


def _write_evidence_file(
    path: Path,
    state: PointingDebugState,
    *,
    extra_header: Iterable[Tuple[str, str]] = (),
) -> None:
    """Write a single debug state to an evidence file with a small header.

    The header lines make the file self-describing in code review; the
    JSON line at the end is the machine-readable payload that a
    subscriber to ``/museum_pointing/debug`` would receive.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    header_lines: List[str] = []
    header_lines.append(f"# Task 7 evidence - debug topic {state.state} payload")
    header_lines.append(f"# debug_topic: {DEFAULT_DEBUG_TOPIC}")
    header_lines.append(f"# topic_type: std_msgs/String")
    header_lines.append(f"# frame_id: {state.frame_id}")
    header_lines.append(f"# reason: {state.reason}")
    for key, value in extra_header:
        header_lines.append(f"# {key}: {value}")
    header_lines.append(f"# payload_json:")
    body = "\n".join(header_lines + [state.to_json(), ""])
    path.write_text(body, encoding="utf-8")


def _write_full_dump(
    path: Path,
    states: Sequence[PointingDebugState],
) -> None:
    """Write every emitted state, one JSON object per line, to ``path``.

    Used as a third (unrequested, but cheap) evidence artefact so a
    reviewer can see all three states side by side.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    lines: List[str] = []
    lines.append("# Task 7 evidence - all debug-topic payload kinds")
    lines.append(f"# debug_topic: {DEFAULT_DEBUG_TOPIC}")
    lines.append(f"# topic_type: std_msgs/String")
    lines.append(f"# count: {len(states)}")
    for state in states:
        lines.append(state.to_json())
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _round_trip_check(states: Sequence[PointingDebugState]) -> None:
    """Sanity-check the JSON round-trip; raise on any mismatch."""
    for state in states:
        restored = PointingDebugState.from_json(state.to_json())
        if restored.to_dict() != state.to_dict():
            raise AssertionError(
                f"round-trip mismatch for {state.state}: "
                f"{restored.to_dict()} != {state.to_dict()}"
            )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="museum_pointing_selector.publish_debug_sample",
        description=(
            "Standalone harness that emits one PointingDebugState of "
            "each kind (CANDIDATE, NO_RESULT, TF_FAILURE) as JSON, "
            "prints them to stdout, and writes task-7 evidence files."
        ),
    )
    parser.add_argument(
        "--evidence-dir",
        type=Path,
        default=DEFAULT_EVIDENCE_DIR,
        help=(
            "Directory to write task-7 evidence files into. "
            f"Defaults to {DEFAULT_EVIDENCE_DIR}."
        ),
    )
    parser.add_argument(
        "--skip-evidence",
        action="store_true",
        help=(
            "Only print the JSON payloads to stdout; do not write "
            "evidence files. Useful when the harness is run in a "
            "context where the evidence dir is not writable."
        ),
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)

    # Build the canonical three-state set, then the two extra NO_RESULT
    # variants so the harness exercises every reason code the plan
    # enumerates.
    states = _build_sample_states() + _build_extra_no_result_states()

    # Round-trip check: catches accidental lossy serialisation.
    _round_trip_check(states)

    # Stdout dump: this is what a `ros2 topic echo` would look like.
    _emit_to_stdout(states)

    if args.skip_evidence:
        return 0

    evidence_dir: Path = args.evidence_dir
    try:
        evidence_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"[error] cannot create evidence dir {evidence_dir}: {exc}",
              file=sys.stderr)
        return 2

    # Pick the single CANDIDATE state (always at index 0) for the
    # "hit" evidence file, and the canonical NO_RESULT state (index 1)
    # for the "no-result" evidence file. Both are the ones the task
    # explicitly requires.
    hit_state = states[0]
    no_result_state = states[1]

    try:
        _write_evidence_file(
            evidence_dir / "task-7-debug-hit.txt",
            hit_state,
            extra_header=[
                ("exhibit_id", hit_state.exhibit_id or ""),
                ("confidence", f"{hit_state.confidence:.4f}"),
                (
                    "ray_origin_3d",
                    ",".join(f"{v:.4f}" for v in (hit_state.ray_origin_3d or [])),
                ),
                (
                    "ray_direction_3d",
                    ",".join(f"{v:.4f}" for v in (hit_state.ray_direction_3d or [])),
                ),
            ],
        )
        _write_evidence_file(
            evidence_dir / "task-7-debug-no-result.txt",
            no_result_state,
            extra_header=[
                ("confidence", f"{no_result_state.confidence:.4f}"),
            ],
        )
        # Bonus third file: every state side by side.
        _write_full_dump(evidence_dir / "task-7-debug-all-states.txt", states)
    except OSError as exc:
        print(f"[error] failed to write evidence file: {exc}", file=sys.stderr)
        return 3

    print("---")
    print(f"wrote: {evidence_dir / 'task-7-debug-hit.txt'}")
    print(f"wrote: {evidence_dir / 'task-7-debug-no-result.txt'}")
    print(f"wrote: {evidence_dir / 'task-7-debug-all-states.txt'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
