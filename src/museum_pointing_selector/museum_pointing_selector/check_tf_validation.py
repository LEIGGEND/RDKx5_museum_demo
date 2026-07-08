"""Standalone harness for plan task-9 TF validation evidence.

This module exercises :class:`TfStatus` and
:func:`validate_map_to_camera_link` against a real
``tf2_ros.buffer.Buffer`` in two phases:

  * Phase A - missing path: spin up a node that owns a Buffer +
    TransformListener but does NOT broadcast anything. The
    validator MUST report ``available=False`` with the missing edge
    ``"map -> camera_link"`` and a non-empty ``last_error``.

  * Phase B - wired path: keep the node alive, additionally
    publish a static transform chain
    ``map -> odom -> base_footprint -> base_link -> camera_link``
    via ``tf2_ros.static_transform_broadcaster.StaticTransformBroadcaster``,
    spin briefly so the listener picks the transforms up, and call
    the validator again. The validator MUST report
    ``available=True`` with an empty ``missing_edges`` list.

The script writes one combined evidence file
(``task-9-tf-status.txt``) containing both phase outputs in a
reviewer-friendly layout.

Why one combined file?
----------------------

Plan task-9 explicitly demands the single file as evidence. Keeping
both phases in the same file makes the contract obvious at a glance
and the file is small enough to read end-to-end.

Why a real Buffer (not a stub)?
-------------------------------

A stub would prove the wrapper's logic, which is already covered by
``test/test_tf_validation.py``. This harness is the *runtime*
evidence: it proves the wrapper talks to ``tf2_ros`` correctly when
the chain is wired and when it is not, which is the only way the
plan task-9 acceptance criteria can be demonstrated.

Usage
-----

    $ python3 -m museum_pointing_selector.check_tf_validation \\
        --evidence-dir /root/robot_ws/.omo/evidence

The script never publishes to ``/sign``. It only spins the
``museum_pointing_selector.tf_validation`` API and the static
transform publisher.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Optional, Sequence, Tuple

# Make the package importable when invoked by absolute path.
_PACKAGE_PARENT = Path(__file__).resolve().parent.parent
if str(_PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_PARENT))

import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402

from geometry_msgs.msg import TransformStamped  # noqa: E402
from tf2_ros.buffer import Buffer  # noqa: E402
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster  # noqa: E402
from tf2_ros.transform_listener import TransformListener  # noqa: E402

from museum_pointing_selector.tf_validation import (  # noqa: E402
    TfStatus,
    format_missing_edge,
    validate_map_to_camera_link,
)


DEFAULT_EVIDENCE_DIR = Path("/root/robot_ws/.omo/evidence")

# How long to spin (seconds) after broadcasting the static chain
# before calling the validator in phase B. tf2_ros delivers static
# transforms asynchronously; 0.5 s is a comfortable upper bound for
# a fresh, in-process test.
DEFAULT_SPIN_AFTER_BROADCAST_SEC = 0.5

# Per-call timeout for the validator in both phases.
# Plan task-9 contract default is 1.0 s; we use 0.5 s here because
# the harness is single-machine, the chain is in-process, and a
# shorter timeout makes the missing-phase failure observable in
# well under a second.
DEFAULT_TIMEOUT_SEC = 0.5


# ---------------------------------------------------------------------------
# Node that owns a Buffer + Listener + StaticTransformBroadcaster
# ---------------------------------------------------------------------------


class _TfHarnessNode(Node):
    """In-process node used by the harness.

    It owns:

      * a ``Buffer`` (the same one the selector node uses),
      * a ``TransformListener`` to keep the buffer in sync with the
        ``/tf_static`` topic,
      * a ``StaticTransformBroadcaster`` for the "wired" phase.
    """

    def __init__(self, node_name: str = "task9_tf_harness") -> None:
        super().__init__(node_name)
        self.buffer = Buffer()
        # spin_thread=False: the harness drives the executor from
        # outside, in the main thread.
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = StaticTransformBroadcaster(self)

    def publish_static_chain(
        self,
        chain: Sequence[Tuple[str, str, Tuple[float, float, float]]],
    ) -> None:
        """Publish each edge in ``chain`` as a static transform.

        ``chain`` is a list of ``(parent, child, (x, y, z))`` tuples;
        rotations are identity (quaternion ``w=1.0``).
        """
        for parent, child, xyz in chain:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.translation.x = float(xyz[0])
            t.transform.translation.y = float(xyz[1])
            t.transform.translation.z = float(xyz[2])
            t.transform.rotation.x = 0.0
            t.transform.rotation.y = 0.0
            t.transform.rotation.z = 0.0
            t.transform.rotation.w = 1.0
            self.broadcaster.sendTransform(t)


# ---------------------------------------------------------------------------
# Status -> JSON-serialisable dict (so the evidence file is fully readable)
# ---------------------------------------------------------------------------


def _status_to_dict(status: TfStatus) -> dict:
    return {
        "available": bool(status.available),
        "missing_edges": list(status.missing_edges),
        "last_error": status.last_error,
    }


# ---------------------------------------------------------------------------
# Phases
# ---------------------------------------------------------------------------


def _run_phase_a(
    node: _TfHarnessNode,
    executor: SingleThreadedExecutor,
    timeout_sec: float,
) -> Tuple[TfStatus, float]:
    """Run the missing-path phase and return ``(status, elapsed_sec)``."""
    # Make sure the executor has had at least one spin cycle so the
    # listener is fully initialised, then call the validator. No
    # transforms have been published, so the validator must return
    # ``available=False`` with the canonical missing edge.
    for _ in range(5):
        executor.spin_once(timeout_sec=0.05)
    start = time.monotonic()
    status = validate_map_to_camera_link(
        node.buffer,
        target_frame="camera_link",
        source_frame="map",
        timeout_sec=timeout_sec,
    )
    elapsed = time.monotonic() - start
    return status, elapsed


def _run_phase_b(
    node: _TfHarnessNode,
    executor: SingleThreadedExecutor,
    timeout_sec: float,
    spin_after_broadcast_sec: float,
) -> Tuple[TfStatus, float]:
    """Run the wired-path phase and return ``(status, elapsed_sec)``."""
    # Static transforms that close the map -> camera_link gap
    # documented in .omo/evidence/task-1-tf-gap.txt.
    chain: Sequence[Tuple[str, str, Tuple[float, float, float]]] = [
        ("map", "odom", (0.0, 0.0, 0.0)),
        ("odom", "base_footprint", (0.0, 0.0, 0.0)),
        ("base_footprint", "base_link", (0.0, 0.0, 0.0)),
        ("base_link", "camera_link", (0.0, 0.0, 0.20)),
    ]
    node.publish_static_chain(chain)
    # Give the listener time to receive the static transforms.
    deadline = time.monotonic() + spin_after_broadcast_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    start = time.monotonic()
    status = validate_map_to_camera_link(
        node.buffer,
        target_frame="camera_link",
        source_frame="map",
        timeout_sec=timeout_sec,
    )
    elapsed = time.monotonic() - start
    return status, elapsed


# ---------------------------------------------------------------------------
# Evidence rendering
# ---------------------------------------------------------------------------


def _render_evidence(
    path: Path,
    phase_a: Tuple[TfStatus, float],
    phase_b: Tuple[TfStatus, float],
    timeout_sec: float,
) -> str:
    """Build the body of the evidence file. Returns it as one string."""
    status_a, elapsed_a = phase_a
    status_b, elapsed_b = phase_b
    payload = {
        "validator": "museum_pointing_selector.tf_validation.validate_map_to_camera_link",
        "timeout_sec": timeout_sec,
        "phase_a_missing": {
            "description": (
                "Buffer + TransformListener exist; no transforms have "
                "been published. The validator must report the canonical "
                "missing edge and a non-empty last_error."
            ),
            "elapsed_sec": round(elapsed_a, 4),
            "result": _status_to_dict(status_a),
        },
        "phase_b_wired": {
            "description": (
                "Same Buffer; static_transform_publisher chain "
                "map -> odom -> base_footprint -> base_link -> camera_link "
                "is now active. The validator must report available=True."
            ),
            "elapsed_sec": round(elapsed_b, 4),
            "result": _status_to_dict(status_b),
        },
    }
    pretty = json.dumps(payload, indent=2, sort_keys=True)
    header = [
        "# Plan task-9 evidence - TF validator status",
        "#",
        "# Two phases, both calling validate_map_to_camera_link on the",
        "# SAME tf2_ros.buffer.Buffer:",
        "#   phase A (missing): no transforms have been published yet.",
        "#   phase B (wired):   the full static chain is active.",
        "#",
        "# The file proves:",
        "#   * available=False with the missing edge in canonical form",
        "#     when the chain is NOT wired,",
        "#   * available=True with an empty missing_edges list when the",
        "#     chain IS wired.",
        "#",
        "# Per-call timeout used by the harness (seconds): "
        f"{timeout_sec}",
        "#",
    ]
    body = "\n".join(header) + pretty + "\n"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(body, encoding="utf-8")
    return body


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="museum_pointing_selector.check_tf_validation",
        description=(
            "Run the plan task-9 TF validator against a real "
            "tf2_ros buffer in two phases (missing + wired) and "
            "write the evidence to task-9-tf-status.txt."
        ),
    )
    parser.add_argument(
        "--evidence-dir",
        type=Path,
        default=DEFAULT_EVIDENCE_DIR,
        help="Directory to write the evidence file into.",
    )
    parser.add_argument(
        "--evidence-name",
        type=str,
        default="task-9-tf-status.txt",
        help="Evidence file name (default: task-9-tf-status.txt).",
    )
    parser.add_argument(
        "--timeout-sec",
        type=float,
        default=DEFAULT_TIMEOUT_SEC,
        help=(
            "Per-call timeout (seconds) passed to "
            "validate_map_to_camera_link. Default 0.5s."
        ),
    )
    parser.add_argument(
        "--spin-after-broadcast-sec",
        type=float,
        default=DEFAULT_SPIN_AFTER_BROADCAST_SEC,
        help=(
            "Time (seconds) to spin the executor after broadcasting "
            "the static chain, so the listener picks it up. "
            "Default 0.5s."
        ),
    )
    parser.add_argument(
        "--skip-evidence",
        action="store_true",
        help="Print the results to stdout but do not write the file.",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    timeout_sec = float(args.timeout_sec)
    spin_after_broadcast_sec = float(args.spin_after_broadcast_sec)

    rclpy.init()
    try:
        node = _TfHarnessNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            phase_a = _run_phase_a(node, executor, timeout_sec=timeout_sec)
            phase_b = _run_phase_b(
                node, executor,
                timeout_sec=timeout_sec,
                spin_after_broadcast_sec=spin_after_broadcast_sec,
            )
        finally:
            executor.remove_node(node)
            node.destroy_node()
    finally:
        rclpy.shutdown()

    # Stdout summary for the human / log file.
    print("phase A (missing):", _status_to_dict(phase_a[0]))
    print(f"phase A elapsed_sec: {phase_a[1]:.4f}")
    print("phase B (wired):  ", _status_to_dict(phase_b[0]))
    print(f"phase B elapsed_sec: {phase_b[1]:.4f}")

    if args.skip_evidence:
        return 0

    evidence_path: Path = args.evidence_dir / args.evidence_name
    try:
        _render_evidence(
            evidence_path, phase_a, phase_b, timeout_sec=timeout_sec,
        )
    except OSError as exc:
        print(f"[error] cannot write evidence file: {exc}", file=sys.stderr)
        return 2
    print("---")
    print(f"wrote: {evidence_path}")

    # Sanity asserts: do not let an obvious regression through.
    assert phase_a[0].available is False, "phase A must report missing"
    assert format_missing_edge("map", "camera_link") in phase_a[0].missing_edges, (
        "phase A missing_edges must contain 'map -> camera_link'"
    )
    assert phase_a[0].last_error, "phase A must surface a last_error"
    assert phase_b[0].available is True, "phase B must report available"
    assert phase_b[0].missing_edges == [], (
        "phase B missing_edges must be empty when the chain is wired"
    )
    # The per-call cap must be honoured. We allow a small overhead
    # for the executor spin, but the validator itself must never
    # block longer than timeout_sec.
    assert phase_a[1] <= timeout_sec + 0.5, (
        f"phase A took {phase_a[1]:.3f}s, expected <= "
        f"{timeout_sec + 0.5:.3f}s"
    )
    assert phase_b[1] <= timeout_sec + 0.5, (
        f"phase B took {phase_b[1]:.3f}s, expected <= "
        f"{timeout_sec + 0.5:.3f}s"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
