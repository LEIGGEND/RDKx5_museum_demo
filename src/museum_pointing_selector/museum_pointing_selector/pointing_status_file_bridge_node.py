from __future__ import annotations

import json
import os
import tempfile
import time
from collections.abc import Mapping
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .pointing_debug_state import DEFAULT_DEBUG_TOPIC


DEFAULT_STATUS_OUTPUT_PATH = (
    "/opt/tros/humble/lib/websocket/webservice/html/TogetheROS/"
    "pointing_status.json"
)


JsonObject = dict[str, object]


def _parse_debug_payload(raw_payload: str) -> tuple[JsonObject | None, str | None]:
    try:
        payload = json.loads(raw_payload)
    except json.JSONDecodeError as exc:
        return None, f"invalid JSON: {exc}"
    if not isinstance(payload, dict):
        return None, f"expected JSON object, got {type(payload).__name__}"
    return dict(payload), None


def _status_document(
    *,
    source_topic: str,
    raw_payload: str | None,
    payload: Mapping[str, object] | None,
    received_wall_time: float | None,
    error: str | None = None,
) -> JsonObject:
    document: JsonObject = {
        "ok": error is None and payload is not None,
        "source_topic": source_topic,
        "received_wall_time": received_wall_time,
        "payload": dict(payload) if payload is not None else None,
    }
    if raw_payload is not None:
        document["raw"] = raw_payload
    if error:
        document["error"] = error
    return document


def _write_status_file(path: Path, document: Mapping[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    body = json.dumps(document, sort_keys=True, separators=(",", ":")) + "\n"
    with tempfile.NamedTemporaryFile(
        "w",
        encoding="utf-8",
        dir=str(path.parent),
        prefix=f".{path.name}.",
        delete=False,
    ) as tmp_file:
        tmp_file.write(body)
        tmp_path = Path(tmp_file.name)
    os.chmod(tmp_path, 0o644)
    os.replace(tmp_path, path)


def _status_write_key(document: Mapping[str, object]) -> tuple[object, object, object, object, object]:
    payload = document.get("payload")
    if isinstance(payload, Mapping):
        return (
            payload.get("state"),
            payload.get("reason"),
            payload.get("exhibit_id"),
            payload.get("confidence"),
            document.get("ok"),
        )
    return (
        document.get("ok"),
        document.get("error"),
        None,
        None,
        None,
    )


def _should_write_status(
    *,
    last_write_monotonic: float | None,
    now_monotonic: float,
    min_write_interval_sec: float,
    last_write_key: tuple[object, object, object, object, object] | None,
    write_key: tuple[object, object, object, object, object],
) -> bool:
    if last_write_monotonic is None or last_write_key is None:
        return True
    if write_key != last_write_key:
        return True
    return (now_monotonic - last_write_monotonic) >= min_write_interval_sec


class PointingStatusFileBridge(Node):
    def __init__(self) -> None:
        super().__init__("pointing_status_file_bridge")
        self.declare_parameter("debug_topic", DEFAULT_DEBUG_TOPIC)
        self.declare_parameter("output_path", DEFAULT_STATUS_OUTPUT_PATH)
        self.declare_parameter("write_initial", True)
        self.declare_parameter("min_write_interval_sec", 0.5)

        self._debug_topic = str(self.get_parameter("debug_topic").value)
        self._output_path = Path(str(self.get_parameter("output_path").value))
        self._min_write_interval_sec = max(
            0.0,
            float(self.get_parameter("min_write_interval_sec").value),
        )
        self._last_write_monotonic: float | None = None
        self._last_write_key: tuple[object, object, object, object, object] | None = None
        self._subscription = self.create_subscription(
            String,
            self._debug_topic,
            self._on_debug,
            10,
        )

        if bool(self.get_parameter("write_initial").value):
            initial_document = _status_document(
                source_topic=self._debug_topic,
                raw_payload=None,
                payload=None,
                received_wall_time=None,
                error=f"waiting for {self._debug_topic}",
            )
            self._write_document(initial_document)
            self._last_write_monotonic = time.monotonic()
            self._last_write_key = _status_write_key(initial_document)

        self.get_logger().info(
            f"Writing {self._debug_topic} browser status to {self._output_path}"
        )

    def _on_debug(self, msg: String) -> None:
        payload, error = _parse_debug_payload(msg.data)
        document = _status_document(
            source_topic=self._debug_topic,
            raw_payload=msg.data,
            payload=payload,
            received_wall_time=self.get_clock().now().nanoseconds / 1_000_000_000.0,
            error=error,
        )
        now_monotonic = time.monotonic()
        write_key = _status_write_key(document)
        if not _should_write_status(
            last_write_monotonic=self._last_write_monotonic,
            now_monotonic=now_monotonic,
            min_write_interval_sec=self._min_write_interval_sec,
            last_write_key=self._last_write_key,
            write_key=write_key,
        ):
            return
        self._write_document(document)
        self._last_write_monotonic = now_monotonic
        self._last_write_key = write_key

    def _write_document(self, document: Mapping[str, object]) -> None:
        try:
            _write_status_file(self._output_path, document)
        except OSError as exc:
            self.get_logger().error(
                f"Failed to write pointing browser status to {self._output_path}: {exc}"
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PointingStatusFileBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
