"""Standalone harness for plan task-9 ``TF_FAILURE`` debug evidence.

Plan task-9 demands evidence that, when the ``map -> camera_link``
transform is unavailable, the museum pointing selector:

  1. publishes a ``TF_FAILURE`` debug state on ``/museum_pointing/debug``,
  2. NEVER publishes anything to ``/sign`` in this scenario.

This module does exactly that, end-to-end:

  * spins up the real :class:`MuseumPointingSelector` ROS 2 node
    (no transforms have been published, so the validator reports
    ``available=False``),
  * subscribes to ``/museum_pointing/debug`` and records the
    received JSON payload,
  * subscribes to ``/sign`` and records the message count (it must
    stay at zero),
  * drives the executor long enough for the periodic TF check to
    fire at least once,
  * writes a single evidence file with both observations.

The harness never publishes to ``/sign``. It only spins the
selector and observes both topics.

Usage
-----

    $ python3 -m museum_pointing_selector.check_debug_tf_fail \\
        --evidence-dir /root/robot_ws/.omo/evidence
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import List, Optional, Sequence

# Make the package importable when invoked by absolute path.
_PACKAGE_PARENT = Path(__file__).resolve().parent.parent
if str(_PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_PARENT))

import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String as StringMsg  # noqa: E402

from museum_pointing_selector.museum_pointing_selector_node import (  # noqa: E402
    DEFAULT_TF_CHECK_TIMEOUT_SEC,
    DEFAULT_TF_RECHECK_PERIOD_SEC,
    MuseumPointingSelector,
)
DEFAULT_EVIDENCE_DIR = Path("/root/robot_ws/.omo/evidence")

# How long to spin the executor (seconds) to let the periodic TF
# check fire at least once. The default re-check period is 2.0 s,
# but the node runs one immediate check on init, so 1.0 s is
# plenty.
DEFAULT_OBSERVATION_WINDOW_SEC = 1.0

# Forces the validator to check a frame pair that cannot be wired
# up by any leftover /tf_static data from previous harness runs.
# The harness's "static chain" check uses "camera_link" too, so
# its latched transforms would otherwise satisfy the validator.
UNIQUE_TEST_CAMERA_FRAME: str = "test9_unused_camera_link"


# ---------------------------------------------------------------------------
# Observer node: subscribes to /sign and /museum_pointing/debug.
# ---------------------------------------------------------------------------


class _ObserverNode(Node):
    """Passive subscriber that records messages on both watched topics."""

    def __init__(
        self,
        sign_topic: str,
        debug_topic: str,
    ) -> None:
        super().__init__("task9_debug_tf_fail_observer")
        self.sign_topic = sign_topic
        self.debug_topic = debug_topic
        self.sign_messages: List[str] = []
        self.debug_messages: List[str] = []
        self._sign_sub = self.create_subscription(
            StringMsg, sign_topic, self._on_sign, 10)
        self._debug_sub = self.create_subscription(
            StringMsg, debug_topic, self._on_debug, 10)

    def _on_sign(self, msg: StringMsg) -> None:
        self.sign_messages.append(msg.data)

    def _on_debug(self, msg: StringMsg) -> None:
        self.debug_messages.append(msg.data)


# ---------------------------------------------------------------------------
# Evidence rendering
# ---------------------------------------------------------------------------


def _render_evidence(
    path: Path,
    sign_messages: Sequence[str],
    debug_messages: Sequence[str],
    observation_window_sec: float,
    tf_recheck_period_sec: float,
    tf_check_timeout_sec: float,
) -> str:
    """Build the body of the evidence file. Returns it as one string."""
    debug_states: List[dict] = []
    for raw in debug_messages:
        try:
            debug_states.append(json.loads(raw))
        except json.JSONDecodeError:
            debug_states.append({"_invalid_json": raw})

    payload = {
        "selector_node": "museum_pointing_selector.museum_pointing_selector_node.MuseumPointingSelector",
        "scenario": (
            "map -> camera_link transform is unavailable (no static "
            "transforms have been published). The selector's "
            "periodic TF check must report TF_FAILURE on the debug "
            "topic and must not publish to /sign."
        ),
        "configuration": {
            "tf_recheck_period_sec": tf_recheck_period_sec,
            "tf_check_timeout_sec": tf_check_timeout_sec,
            "observation_window_sec": observation_window_sec,
            "camera_frame": UNIQUE_TEST_CAMERA_FRAME,
            "rationale": (
                "camera_frame is overridden to a name not published "
                "by any other node, so leftover /tf_static data from "
                "previous harness runs cannot accidentally satisfy "
                "the validator."
            ),
        },
        "sign_topic": {
            "name": "/sign",
            "messages_received": len(sign_messages),
            "sample": list(sign_messages[:3]),
        },
        "debug_topic": {
            "name": "/museum_pointing/debug",
            "messages_received": len(debug_messages),
            "states": debug_states,
        },
        "assertions": {
            "sign_quiet": len(sign_messages) == 0,
            "debug_has_tf_failure": any(
                s.get("state") == "TF_FAILURE" for s in debug_states
            ),
            "debug_first_state": (
                debug_states[0].get("state") if debug_states else None
            ),
        },
    }
    pretty = json.dumps(payload, indent=2, sort_keys=True)
    header = [
        "# Plan task-9 evidence - TF failure reaches debug path,",
        "# /sign is untouched.",
        "#",
        "# The museum_pointing_selector node was spun with NO",
        "# static_transform_publisher active, so the periodic",
        "# validate_map_to_camera_link() call must return",
        "# available=False. The selector must:",
        "#   1. emit a TF_FAILURE PointingDebugState on",
        "#      /museum_pointing/debug,",
        "#   2. NOT publish anything to /sign.",
        "#",
        "# tf_recheck_period_sec: "
        f"{tf_recheck_period_sec}",
        "# tf_check_timeout_sec:  "
        f"{tf_check_timeout_sec}",
        "# observation_window_sec: "
        f"{observation_window_sec}",
        f"# camera_frame: {UNIQUE_TEST_CAMERA_FRAME}",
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
        prog="museum_pointing_selector.check_debug_tf_fail",
        description=(
            "Spin the real MuseumPointingSelector node with no TF "
            "chain wired, watch /sign and /museum_pointing/debug, "
            "and write the evidence to task-9-debug-tf-fail.txt."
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
        default="task-9-debug-tf-fail.txt",
        help="Evidence file name (default: task-9-debug-tf-fail.txt).",
    )
    parser.add_argument(
        "--observation-window-sec",
        type=float,
        default=DEFAULT_OBSERVATION_WINDOW_SEC,
        help=(
            "Time (seconds) to spin the executor and let the "
            "selector's periodic TF check fire. Default 1.0s, which "
            "covers the on-init immediate check."
        ),
    )
    parser.add_argument(
        "--tf-recheck-period-sec",
        type=float,
        default=DEFAULT_TF_RECHECK_PERIOD_SEC,
        help=(
            "Override the selector's periodic re-check period. "
            "Default: the in-code default (2.0 s)."
        ),
    )
    parser.add_argument(
        "--tf-check-timeout-sec",
        type=float,
        default=DEFAULT_TF_CHECK_TIMEOUT_SEC,
        help=(
            "Override the selector's per-call TF check timeout. "
            "Default: the in-code default (1.0 s)."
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
    observation_window_sec = float(args.observation_window_sec)
    tf_recheck_period_sec = float(args.tf_recheck_period_sec)
    tf_check_timeout_sec = float(args.tf_check_timeout_sec)

    rclpy.init()
    try:
        observer = _ObserverNode(
            sign_topic="/sign",
            debug_topic="/museum_pointing/debug",
        )
        # The selector runs one immediate TF check in __init__.
        # Pass parameter_overrides so that check (and every later
        # periodic check) targets UNIQUE_TEST_CAMERA_FRAME - a
        # frame nothing else publishes, so stale /tf_static data
        # cannot accidentally satisfy the validator.
        selector = MuseumPointingSelector(
            parameter_overrides=[
                Parameter(
                    "camera_frame",
                    Parameter.Type.STRING,
                    UNIQUE_TEST_CAMERA_FRAME,
                ),
            ],
        )
        executor = SingleThreadedExecutor()
        executor.add_node(observer)
        executor.add_node(selector)
        try:
            deadline = time.monotonic() + observation_window_sec
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
        finally:
            last_status = selector.last_tf_status
            last_debug = selector.last_debug_payload
            executor.remove_node(observer)
            executor.remove_node(selector)
            observer.destroy_node()
            selector.destroy_node()
    finally:
        rclpy.shutdown()

    # Stdout summary.
    print(f"sign messages:        {len(observer.sign_messages)}")
    print(f"debug messages:       {len(observer.debug_messages)}")
    print(f"last_tf_status:       {last_status}")
    print(f"last_debug_payload:   {last_debug}")

    if args.skip_evidence:
        return 0

    evidence_path: Path = args.evidence_dir / args.evidence_name
    try:
        _render_evidence(
            evidence_path,
            sign_messages=observer.sign_messages,
            debug_messages=observer.debug_messages,
            observation_window_sec=observation_window_sec,
            tf_recheck_period_sec=tf_recheck_period_sec,
            tf_check_timeout_sec=tf_check_timeout_sec,
        )
    except OSError as exc:
        print(f"[error] cannot write evidence file: {exc}", file=sys.stderr)
        return 2
    print("---")
    print(f"wrote: {evidence_path}")

    # Hard asserts: do not let a regression through.
    assert len(observer.sign_messages) == 0, (
        "FAIL: /sign received a message while TF was unavailable"
    )
    assert len(observer.debug_messages) > 0, (
        "FAIL: /museum_pointing/debug received no message"
    )
    assert any(
        json.loads(m).get("state") == "TF_FAILURE"
        for m in observer.debug_messages
    ), (
        "FAIL: /museum_pointing/debug did not carry a TF_FAILURE state"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
