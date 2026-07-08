import math
from typing import Optional, Tuple

import rclpy
from ai_msgs.msg import PerceptionTargets, Roi
from geometry_msgs.msg import Twist
from rclpy.node import Node


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')

        self.declare_parameter('detection_topic', '/hobot_mono2d_body_detection')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('image_width', 800.0)
        self.declare_parameter('image_height', 600.0)
        self.declare_parameter('target_height_ratio', 0.75)
        self.declare_parameter('deadband_x_ratio', 0.06)
        self.declare_parameter('deadband_height_ratio', 0.05)
        self.declare_parameter('linear_kp', 0.7)
        self.declare_parameter('angular_kp', 1.2)
        self.declare_parameter('max_linear_speed', 0.25)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('min_confidence', 0.0)
        self.declare_parameter('target_timeout_sec', 0.6)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('person_target_types', ['person', 'body', '人体'])
        self.declare_parameter('person_roi_types', ['body', 'person', '人体'])

        self.detection_topic = self.get_parameter('detection_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.image_width = float(self.get_parameter('image_width').value)
        self.image_height = float(self.get_parameter('image_height').value)
        self.target_height_ratio = float(self.get_parameter('target_height_ratio').value)
        self.deadband_x_ratio = float(self.get_parameter('deadband_x_ratio').value)
        self.deadband_height_ratio = float(self.get_parameter('deadband_height_ratio').value)
        self.linear_kp = float(self.get_parameter('linear_kp').value)
        self.angular_kp = float(self.get_parameter('angular_kp').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.target_timeout_sec = float(self.get_parameter('target_timeout_sec').value)
        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.person_target_types = self._normalize_tokens(
            self.get_parameter('person_target_types').value
        )
        self.person_roi_types = self._normalize_tokens(
            self.get_parameter('person_roi_types').value
        )

        self.last_target: Optional[Tuple[float, float, float]] = None
        self.last_target_time = self.get_clock().now()
        self.last_stop_sent = False

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.detection_sub = self.create_subscription(
            PerceptionTargets,
            self.detection_topic,
            self.detection_callback,
            10,
        )

        timer_period = 1.0 / max(self.control_rate_hz, 1.0)
        self.control_timer = self.create_timer(timer_period, self.control_callback)

        self.get_logger().info(
            f'person_follower started: {self.detection_topic} -> {self.cmd_vel_topic}'
        )

    def detection_callback(self, msg: PerceptionTargets) -> None:
        best_roi = self.select_person_roi(msg)
        if best_roi is None:
            return

        rect = best_roi.rect
        center_x = float(rect.x_offset) + float(rect.width) / 2.0
        height_ratio = float(rect.height) / max(self.image_height, 1.0)
        confidence = float(best_roi.confidence)
        self.last_target = (center_x, height_ratio, confidence)
        self.last_target_time = self.get_clock().now()
        self.last_stop_sent = False

    def control_callback(self) -> None:
        if self.last_target is None or self.target_is_stale():
            self.publish_stop_once()
            return

        center_x, height_ratio, confidence = self.last_target
        x_error = (center_x - self.image_width / 2.0) / max(self.image_width / 2.0, 1.0)
        height_error = self.target_height_ratio - height_ratio

        twist = Twist()
        if abs(x_error) > self.deadband_x_ratio:
            twist.angular.z = self.clamp(-self.angular_kp * x_error, self.max_angular_speed)

        if abs(height_error) > self.deadband_height_ratio:
            twist.linear.x = self.clamp(self.linear_kp * height_error, self.max_linear_speed)

        self.cmd_vel_pub.publish(twist)
        self.get_logger().debug(
            f'person target center_x={center_x:.1f}, height_ratio={height_ratio:.3f}, '
            f'confidence={confidence:.2f}, linear={twist.linear.x:.3f}, angular={twist.angular.z:.3f}'
        )

    def select_person_roi(self, msg: PerceptionTargets) -> Optional[Roi]:
        best_roi = None
        best_area = 0
        for target in msg.targets:
            target_matches = self.is_person_target(target.type)
            for roi in target.rois:
                if not target_matches and not self.is_person_roi(roi.type):
                    continue
                if roi.confidence < self.min_confidence:
                    continue
                area = int(roi.rect.width) * int(roi.rect.height)
                if area > best_area:
                    best_area = area
                    best_roi = roi
        return best_roi

    def target_is_stale(self) -> bool:
        age = self.get_clock().now() - self.last_target_time
        return age.nanoseconds / 1_000_000_000.0 > self.target_timeout_sec

    def publish_stop_once(self) -> None:
        if self.last_stop_sent:
            return
        self.cmd_vel_pub.publish(Twist())
        self.last_stop_sent = True

    def is_person_target(self, target_type: str) -> bool:
        return self.token_matches(target_type, self.person_target_types)

    def is_person_roi(self, roi_type: str) -> bool:
        return bool(roi_type) and self.token_matches(roi_type, self.person_roi_types)

    @staticmethod
    def token_matches(value: str, allowed_tokens) -> bool:
        normalized = value.strip().lower()
        return any(token in normalized for token in allowed_tokens)

    @staticmethod
    def _normalize_tokens(values) -> list:
        return [str(value).strip().lower() for value in values if str(value).strip()]

    @staticmethod
    def clamp(value: float, limit: float) -> float:
        limit = abs(limit)
        if not math.isfinite(value):
            return 0.0
        return max(-limit, min(limit, value))


def main(args=None):
    rclpy.init(args=args)
    node = PersonFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
