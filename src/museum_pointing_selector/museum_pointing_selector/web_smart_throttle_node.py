from __future__ import annotations

from dataclasses import dataclass, field
from typing import Generic, TypeVar

import rclpy
from ai_msgs.msg import PerceptionTargets
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


DEFAULT_INPUT_TOPIC = '/hobot_mono2d_body_detection'
DEFAULT_OUTPUT_TOPIC = '/museum_pointing/web_smart'
DEFAULT_MAX_OUTPUT_FPS = 8.0


MessageType = TypeVar('MessageType')


@dataclass
class LatestMessageThrottle(Generic[MessageType]):
    min_publish_interval_sec: float
    _last_publish_time_sec: float | None = field(init=False, default=None)
    _pending_message: MessageType | None = field(init=False, default=None)

    def __post_init__(self) -> None:
        self.min_publish_interval_sec = max(0.0, float(self.min_publish_interval_sec))

    def on_message(self, message: MessageType, now_sec: float) -> MessageType | None:
        if self._should_publish(now_sec):
            self._last_publish_time_sec = now_sec
            self._pending_message = None
            return message
        self._pending_message = message
        return None

    def flush(self, now_sec: float) -> MessageType | None:
        if self._pending_message is None:
            return None
        if not self._should_publish(now_sec):
            return None
        message = self._pending_message
        self._pending_message = None
        self._last_publish_time_sec = now_sec
        return message

    def _should_publish(self, now_sec: float) -> bool:
        if self.min_publish_interval_sec <= 0.0:
            return True
        if self._last_publish_time_sec is None:
            return True
        return (now_sec - self._last_publish_time_sec) >= self.min_publish_interval_sec


class WebSmartThrottleNode(Node):
    def __init__(self) -> None:
        super().__init__('web_smart_throttle')
        self.declare_parameter('input_topic', DEFAULT_INPUT_TOPIC)
        self.declare_parameter('output_topic', DEFAULT_OUTPUT_TOPIC)
        self.declare_parameter('max_output_fps', DEFAULT_MAX_OUTPUT_FPS)

        self._input_topic: str = str(self.get_parameter('input_topic').value)
        self._output_topic: str = str(self.get_parameter('output_topic').value)
        self._max_output_fps: float = max(
            0.0,
            float(self.get_parameter('max_output_fps').value),
        )
        min_publish_interval_sec = 0.0
        if self._max_output_fps > 0.0:
            min_publish_interval_sec = 1.0 / self._max_output_fps
        self._throttle: LatestMessageThrottle[PerceptionTargets] = LatestMessageThrottle(
            min_publish_interval_sec,
        )

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._publisher = self.create_publisher(
            PerceptionTargets,
            self._output_topic,
            qos,
        )
        self._subscription = self.create_subscription(
            PerceptionTargets,
            self._input_topic,
            self._on_message,
            qos,
        )
        self._flush_timer = None
        if min_publish_interval_sec > 0.0:
            self._flush_timer = self.create_timer(
                max(0.01, min_publish_interval_sec / 2.0),
                self._on_flush_timer,
            )

        self.get_logger().info(
            'web_smart_throttle started (input_topic=%s, output_topic=%s, max_output_fps=%.2f)' % (
                self._input_topic,
                self._output_topic,
                self._max_output_fps,
            )
        )

    def _on_message(self, msg: PerceptionTargets) -> None:
        publish_now = self._throttle.on_message(msg, self._now_sec())
        if publish_now is not None:
            self._publisher.publish(publish_now)

    def _on_flush_timer(self) -> None:
        publish_now = self._throttle.flush(self._now_sec())
        if publish_now is not None:
            self._publisher.publish(publish_now)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = WebSmartThrottleNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
