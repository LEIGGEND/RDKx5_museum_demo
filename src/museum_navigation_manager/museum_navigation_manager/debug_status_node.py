from __future__ import annotations

import json
import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Deque, Dict, Iterable, Mapping

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32, String


DEFAULT_STATUS_TOPIC = '/museum_debug/status'
DEFAULT_DEBUG_POSE_SUMMARY_TOPIC = '/museum_navigation/debug_pose_summary'
DEFAULT_NAVIGATION_STATUS_TOPIC = '/museum_navigation/status'
DEFAULT_STATUS_SUMMARY_TOPIC = '/museum_navigation/status_summary'
DEFAULT_TTS_TOPIC = '/tts_text'
DEFAULT_ASR_TOPIC = '/asr_text'
DEFAULT_AMCL_POSE_TOPIC = '/amcl_pose'
DEFAULT_POINTING_DEBUG_TOPIC = '/museum_pointing/debug'
DEFAULT_CMD_VEL_TOPIC = '/cmd_vel'
DEFAULT_ODOM_TOPIC = '/odom'
DEFAULT_BATTERY_TOPIC = '/bat_vol'

DEFAULT_STATUS_PERIOD_SEC = 1.0
DEFAULT_HISTORY_LIMIT = 8


@dataclass
class TopicSnapshot:
    value: Any = None
    updated_at_monotonic: float = 0.0

    def update(self, value: Any) -> None:
        self.value = value
        self.updated_at_monotonic = time.monotonic()

    def age_sec(self) -> float | None:
        if self.updated_at_monotonic <= 0.0:
            return None
        return max(0.0, time.monotonic() - self.updated_at_monotonic)


class MuseumDebugStatus(Node):
    def __init__(self) -> None:
        super().__init__('museum_debug_status')

        self.declare_parameter('status_topic', DEFAULT_STATUS_TOPIC)
        self.declare_parameter('debug_pose_summary_topic', DEFAULT_DEBUG_POSE_SUMMARY_TOPIC)
        self.declare_parameter('navigation_status_topic', DEFAULT_NAVIGATION_STATUS_TOPIC)
        self.declare_parameter('status_summary_topic', DEFAULT_STATUS_SUMMARY_TOPIC)
        self.declare_parameter('tts_topic', DEFAULT_TTS_TOPIC)
        self.declare_parameter('asr_topic', DEFAULT_ASR_TOPIC)
        self.declare_parameter('amcl_pose_topic', DEFAULT_AMCL_POSE_TOPIC)
        self.declare_parameter('pointing_debug_topic', DEFAULT_POINTING_DEBUG_TOPIC)
        self.declare_parameter('cmd_vel_topic', DEFAULT_CMD_VEL_TOPIC)
        self.declare_parameter('odom_topic', DEFAULT_ODOM_TOPIC)
        self.declare_parameter('battery_topic', DEFAULT_BATTERY_TOPIC)
        self.declare_parameter('publish_period_sec', DEFAULT_STATUS_PERIOD_SEC)
        self.declare_parameter('history_limit', DEFAULT_HISTORY_LIMIT)

        self.status_topic = str(self.get_parameter('status_topic').value)
        self.debug_pose_summary_topic = str(self.get_parameter('debug_pose_summary_topic').value)
        self.navigation_status_topic = str(self.get_parameter('navigation_status_topic').value)
        self.status_summary_topic = str(self.get_parameter('status_summary_topic').value)
        self.tts_topic = str(self.get_parameter('tts_topic').value)
        self.asr_topic = str(self.get_parameter('asr_topic').value)
        self.amcl_pose_topic = str(self.get_parameter('amcl_pose_topic').value)
        self.pointing_debug_topic = str(self.get_parameter('pointing_debug_topic').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.battery_topic = str(self.get_parameter('battery_topic').value)
        self.publish_period_sec = max(0.1, float(self.get_parameter('publish_period_sec').value))
        self.history_limit = max(1, int(self.get_parameter('history_limit').value))

        self.navigation_status = TopicSnapshot()
        self.status_summary = TopicSnapshot()
        self.tts = TopicSnapshot()
        self.asr = TopicSnapshot()
        self.amcl_pose = TopicSnapshot()
        self.pointing_debug = TopicSnapshot()
        self.cmd_vel = TopicSnapshot()
        self.odom = TopicSnapshot()
        self.battery = TopicSnapshot()

        self.tts_history: Deque[Mapping[str, Any]] = deque(maxlen=self.history_limit)
        self.asr_history: Deque[Mapping[str, Any]] = deque(maxlen=self.history_limit)

        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.debug_pose_summary_pub = self.create_publisher(String, self.debug_pose_summary_topic, 10)

        self.create_subscription(String, self.navigation_status_topic, self._on_navigation_status, 10)
        self.create_subscription(String, self.status_summary_topic, self._on_status_summary, 10)
        self.create_subscription(String, self.tts_topic, self._on_tts, 10)
        self.create_subscription(String, self.asr_topic, self._on_asr, 10)
        self.create_subscription(PoseWithCovarianceStamped, self.amcl_pose_topic, self._on_amcl_pose, 10)
        self.create_subscription(String, self.pointing_debug_topic, self._on_pointing_debug, 10)
        self.create_subscription(Twist, self.cmd_vel_topic, self._on_cmd_vel, 10)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.create_subscription(Float32, self.battery_topic, self._on_battery, 10)

        self.create_timer(self.publish_period_sec, self._publish_status)
        self.get_logger().info(
            'museum_debug_status started: '
            f'status={self.status_topic}, summary={self.debug_pose_summary_topic}, '
            f'nav_json={self.navigation_status_topic}, nav={self.status_summary_topic}, '
            f'tts={self.tts_topic}, asr={self.asr_topic}, '
            f'amcl={self.amcl_pose_topic}, pointing={self.pointing_debug_topic}, '
            f'cmd_vel={self.cmd_vel_topic}, odom={self.odom_topic}, battery={self.battery_topic}'
        )

    @staticmethod
    def _yaw_from_quaternion(quaternion) -> float:
        x = float(quaternion.x)
        y = float(quaternion.y)
        z = float(quaternion.z)
        w = float(quaternion.w)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(value: float) -> float:
        return math.atan2(math.sin(value), math.cos(value))

    def _compute_navigation_debug(self) -> dict[str, Any] | None:
        nav_status = self.navigation_status.value
        amcl_pose = self.amcl_pose.value
        cmd_vel = self.cmd_vel.value
        odom = self.odom.value
        if not any(isinstance(value, dict) for value in (nav_status, amcl_pose, cmd_vel, odom)):
            return None

        target_x = nav_status.get('target_x') if isinstance(nav_status, dict) else None
        target_y = nav_status.get('target_y') if isinstance(nav_status, dict) else None
        target_yaw = nav_status.get('target_yaw') if isinstance(nav_status, dict) else None
        robot_x = amcl_pose.get('x') if isinstance(amcl_pose, dict) else None
        robot_y = amcl_pose.get('y') if isinstance(amcl_pose, dict) else None
        robot_yaw = amcl_pose.get('yaw') if isinstance(amcl_pose, dict) else None
        dx = dy = dyaw = None
        if all(isinstance(value, (int, float)) for value in (target_x, target_y, robot_x, robot_y)):
            dx = round(float(target_x) - float(robot_x), 3)
            dy = round(float(target_y) - float(robot_y), 3)
        if isinstance(target_yaw, (int, float)) and isinstance(robot_yaw, (int, float)):
            dyaw = round(self._normalize_angle(float(target_yaw) - float(robot_yaw)), 3)

        return {
            'target_x': self._round_optional(target_x),
            'target_y': self._round_optional(target_y),
            'target_yaw': self._round_optional(target_yaw),
            'target_frame': nav_status.get('target_frame') if isinstance(nav_status, dict) else None,
            'robot_x': self._round_optional(robot_x),
            'robot_y': self._round_optional(robot_y),
            'robot_yaw': self._round_optional(robot_yaw),
            'dx': dx,
            'dy': dy,
            'dyaw': dyaw,
            'cmd_vx': cmd_vel.get('linear_x') if isinstance(cmd_vel, dict) else None,
            'cmd_vy': cmd_vel.get('linear_y') if isinstance(cmd_vel, dict) else None,
            'cmd_wz': cmd_vel.get('angular_z') if isinstance(cmd_vel, dict) else None,
            'odom_vx': odom.get('linear_x') if isinstance(odom, dict) else None,
            'odom_vy': odom.get('linear_y') if isinstance(odom, dict) else None,
            'odom_wz': odom.get('angular_z') if isinstance(odom, dict) else None,
        }

    def _format_navigation_debug_summary(self, nav_debug: dict[str, Any] | None) -> str:
        if not nav_debug:
            return '目标/定位调试: 暂无可用数据'

        def _fmt(key: str) -> str:
            value = nav_debug.get(key)
            if value is None:
                return '--'
            if isinstance(value, float):
                return f'{value:.3f}'
            return str(value)

        return (
            '目标/定位调试: '
            f'tgt=({_fmt("target_x")},{_fmt("target_y")},{_fmt("target_yaw")}) '
            f'robot=({_fmt("robot_x")},{_fmt("robot_y")},{_fmt("robot_yaw")}) '
            f'd=({_fmt("dx")},{_fmt("dy")},{_fmt("dyaw")}) '
            f'cmd=({_fmt("cmd_vx")},{_fmt("cmd_vy")},{_fmt("cmd_wz")}) '
            f'odom=({_fmt("odom_vx")},{_fmt("odom_vy")},{_fmt("odom_wz")})'
        )

    def _on_navigation_status(self, msg: String) -> None:
        text = msg.data.strip()
        try:
            parsed = json.loads(text) if text else {}
        except json.JSONDecodeError:
            parsed = {'raw': text}
        self.navigation_status.update(parsed)

    def _record_text_history(self, history: Deque[Mapping[str, Any]], text: str) -> None:
        history.append({
            'text': text,
            'received_at': self._now_iso(),
            'length': len(text),
        })

    def _on_status_summary(self, msg: String) -> None:
        self.status_summary.update(msg.data.strip())

    def _on_tts(self, msg: String) -> None:
        text = msg.data.strip()
        self.tts.update(text)
        if text:
            self._record_text_history(self.tts_history, text)

    def _on_asr(self, msg: String) -> None:
        text = msg.data.strip()
        self.asr.update(text)
        if text:
            self._record_text_history(self.asr_history, text)

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        pose = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        covariance = msg.pose.covariance
        self.amcl_pose.update({
            'x': round(float(pose.x), 3),
            'y': round(float(pose.y), 3),
            'yaw': round(self._yaw_from_quaternion(orientation), 3),
            'covariance_xy': round(float(covariance[0] + covariance[7]), 4),
            'covariance_yaw': round(float(covariance[35]), 4),
            'frame_id': msg.header.frame_id,
        })

    def _on_pointing_debug(self, msg: String) -> None:
        text = msg.data.strip()
        try:
            parsed = json.loads(text) if text else {}
        except json.JSONDecodeError:
            parsed = {'raw': text}
        self.pointing_debug.update(parsed)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel.update({
            'linear_x': round(float(msg.linear.x), 3),
            'linear_y': round(float(msg.linear.y), 3),
            'angular_z': round(float(msg.angular.z), 3),
        })

    def _on_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        twist = msg.twist.twist
        self.odom.update({
            'x': round(float(pose.x), 3),
            'y': round(float(pose.y), 3),
            'yaw': round(self._yaw_from_quaternion(orientation), 3),
            'linear_x': round(float(twist.linear.x), 3),
            'linear_y': round(float(twist.linear.y), 3),
            'angular_z': round(float(twist.angular.z), 3),
            'frame_id': msg.header.frame_id,
            'child_frame_id': msg.child_frame_id,
        })

    def _on_battery(self, msg: Float32) -> None:
        self.battery.update(round(float(msg.data), 3))

    def _topic_payload(self, snapshot: TopicSnapshot) -> dict[str, Any]:
        return {
            'value': snapshot.value,
            'updated_at': self._iso_from_snapshot(snapshot),
            'age_sec': self._round_optional(snapshot.age_sec()),
        }

    def _publish_status(self) -> None:
        nav_debug = self._compute_navigation_debug()
        payload = {
            'generated_at': self._now_iso(),
            'topics': {
                'navigation_status': self._topic_payload(self.navigation_status),
                'navigation_status_summary': self._topic_payload(self.status_summary),
                    'tts_text': self._topic_payload(self.tts),
                'asr_text': self._topic_payload(self.asr),
                'amcl_pose': self._topic_payload(self.amcl_pose),
                'museum_pointing_debug': self._topic_payload(self.pointing_debug),
                'cmd_vel': self._topic_payload(self.cmd_vel),
                'odom': self._topic_payload(self.odom),
                'battery_voltage': self._topic_payload(self.battery),
                'navigation_debug': {
                    'value': nav_debug,
                    'updated_at': self._now_iso(),
                    'age_sec': 0.0,
                },
            },
            'recent_audio': {
                'tts': list(self.tts_history),
                'asr': list(self.asr_history),
            },
            'publisher_counts': self._publisher_counts(),
            'subscriber_counts': self._subscriber_counts(),
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False, sort_keys=True)))
        self.debug_pose_summary_pub.publish(
            String(data=self._format_navigation_debug_summary(nav_debug))
        )

    def _publisher_counts(self) -> dict[str, int]:
        topics = [
            self.debug_pose_summary_topic,
            self.navigation_status_topic,
            self.status_summary_topic,
            self.tts_topic,
            self.asr_topic,
            self.amcl_pose_topic,
            self.pointing_debug_topic,
            self.cmd_vel_topic,
            self.odom_topic,
            self.battery_topic,
        ]
        return {topic: int(self.count_publishers(topic)) for topic in topics}

    def _subscriber_counts(self) -> dict[str, int]:
        return {self.status_topic: int(self.count_subscribers(self.status_topic))}

    def _iso_from_snapshot(self, snapshot: TopicSnapshot) -> str | None:
        if snapshot.updated_at_monotonic <= 0.0:
            return None
        age = snapshot.age_sec()
        if age is None:
            return None
        return self._now_iso(age_sec=age)

    @staticmethod
    def _round_optional(value: float | None) -> float | None:
        if value is None:
            return None
        return round(float(value), 3)

    def _now_iso(self, *, age_sec: float = 0.0) -> str:
        wall_time = time.time() - max(0.0, age_sec)
        return time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(wall_time))


def main(args: Iterable[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MuseumDebugStatus()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
