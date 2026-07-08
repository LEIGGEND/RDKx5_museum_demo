import math
from enum import Enum
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger


class LocalizationState(str, Enum):
    IDLE = 'IDLE'
    STARTING = 'STARTING'
    LOCALIZING = 'LOCALIZING'
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'


class AmclGlobalLocalizer(Node):
    def __init__(self) -> None:
        super().__init__('amcl_global_localizer')

        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('status_topic', '/amcl_global_localizer/status')
        self.declare_parameter('result_pose_topic', '/amcl_global_localizer/result_pose')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('command_service', '/amcl_global_localizer/localize')
        self.declare_parameter('state_service', '/amcl_global_localizer/state')
        self.declare_parameter('global_localization_service', '/reinitialize_global_localization')
        self.declare_parameter('nomotion_update_service', '/request_nomotion_update')
        self.declare_parameter('spin_in_place', False)
        self.declare_parameter('angular_speed', 0.45)
        self.declare_parameter('spin_duration_sec', 14.0)
        self.declare_parameter('timeout_sec', 30.0)
        self.declare_parameter('pose_covariance_xy_threshold', 0.35)
        self.declare_parameter('pose_covariance_yaw_threshold', 0.40)
        self.declare_parameter('sample_timeout_sec', 1.5)
        self.declare_parameter('poll_rate_hz', 5.0)

        self.amcl_pose_topic = str(self.get_parameter('amcl_pose_topic').value)
        self.status_topic = str(self.get_parameter('status_topic').value)
        self.result_pose_topic = str(self.get_parameter('result_pose_topic').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.command_service_name = str(self.get_parameter('command_service').value)
        self.state_service_name = str(self.get_parameter('state_service').value)
        self.global_localization_service_name = str(
            self.get_parameter('global_localization_service').value
        )
        self.nomotion_update_service_name = str(
            self.get_parameter('nomotion_update_service').value
        )
        self.spin_in_place = bool(self.get_parameter('spin_in_place').value)
        self.angular_speed = abs(float(self.get_parameter('angular_speed').value))
        self.spin_duration_sec = max(0.0, float(self.get_parameter('spin_duration_sec').value))
        self.timeout_sec = max(1.0, float(self.get_parameter('timeout_sec').value))
        self.pose_covariance_xy_threshold = max(
            0.0, float(self.get_parameter('pose_covariance_xy_threshold').value)
        )
        self.pose_covariance_yaw_threshold = max(
            0.0, float(self.get_parameter('pose_covariance_yaw_threshold').value)
        )
        self.sample_timeout_sec = max(0.1, float(self.get_parameter('sample_timeout_sec').value))
        poll_rate_hz = max(1.0, float(self.get_parameter('poll_rate_hz').value))

        service_group = MutuallyExclusiveCallbackGroup()
        client_group = ReentrantCallbackGroup()

        pose_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.status_pub = self.create_publisher(String, self.status_topic, status_qos)
        self.result_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, self.result_pose_topic, pose_qos
        )
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            self.amcl_pose_topic,
            self._on_amcl_pose,
            pose_qos,
        )

        self.localize_srv = self.create_service(
            Trigger,
            self.command_service_name,
            self._on_localize_request,
            callback_group=service_group,
        )
        self.state_srv = self.create_service(
            Trigger,
            self.state_service_name,
            self._on_state_request,
            callback_group=service_group,
        )

        self.global_localization_client = self.create_client(
            Empty,
            self.global_localization_service_name,
            callback_group=client_group,
        )
        self.nomotion_update_client = self.create_client(
            Empty,
            self.nomotion_update_service_name,
            callback_group=client_group,
        )

        self.state = LocalizationState.IDLE
        self.last_pose: Optional[PoseWithCovarianceStamped] = None
        self.last_pose_time = self.get_clock().now()
        self.localization_start_time = self.get_clock().now()
        self.spin_started_time: Optional[rclpy.time.Time] = None
        self.spin_completed = False
        self.global_localization_future = None
        self.nomotion_update_future = None
        self.timer = self.create_timer(1.0 / poll_rate_hz, self._on_timer)

        self._publish_status('ready: waiting for localization command')
        self.get_logger().info(
            'amcl_global_localizer started '
            f'(service={self.command_service_name}, amcl_pose={self.amcl_pose_topic}, '
            f'global_localization_service={self.global_localization_service_name})'
        )

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self.last_pose = msg
        now = self.get_clock().now()
        self.last_pose_time = now

        if self.state in (
            LocalizationState.STARTING,
            LocalizationState.LOCALIZING,
            LocalizationState.FAILED,
        ) and self._pose_is_ready(now):
            self._mark_succeeded(
                msg,
                'global localization ready; current AMCL pose is fresh and below covariance threshold',
            )

    def _on_localize_request(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self.state in (LocalizationState.STARTING, LocalizationState.LOCALIZING):
            response.success = False
            response.message = 'global localization already running'
            return response

        if not self.global_localization_client.wait_for_service(timeout_sec=2.0):
            response.success = False
            response.message = (
                f'global localization service unavailable: '
                f'{self.global_localization_service_name}'
            )
            self._transition(LocalizationState.FAILED, response.message)
            return response

        self.localization_start_time = self.get_clock().now()
        self.spin_started_time = None
        self.spin_completed = False
        self.global_localization_future = self.global_localization_client.call_async(Empty.Request())
        self.global_localization_future.add_done_callback(self._on_global_localization_done)
        self._transition(
            LocalizationState.STARTING,
            'global localization service called; waiting for AMCL reset acknowledgment',
        )

        response.success = True
        response.message = 'global localization requested'
        return response

    def _on_state_request(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        response.success = True
        response.message = self._state_summary()
        return response

    def _on_timer(self) -> None:
        if self.state not in (LocalizationState.STARTING, LocalizationState.LOCALIZING):
            return

        now = self.get_clock().now()
        elapsed = (now - self.localization_start_time).nanoseconds / 1_000_000_000.0
        if elapsed > self.timeout_sec:
            self._stop_spin()
            self._transition(LocalizationState.FAILED, 'global localization timed out')
            return

        if self.state == LocalizationState.LOCALIZING and self.spin_in_place and not self.spin_completed:
            spin_elapsed = (now - self.spin_started_time).nanoseconds / 1_000_000_000.0
            if spin_elapsed < self.spin_duration_sec:
                twist = Twist()
                twist.angular.z = self.angular_speed
                self.cmd_vel_pub.publish(twist)
            else:
                self._stop_spin()
                self.spin_completed = True
                self._request_nomotion_update()

        if self.last_pose is None:
            return

        if self.state in (LocalizationState.STARTING, LocalizationState.LOCALIZING) and self._pose_is_ready(now):
            self._mark_succeeded(
                self.last_pose,
                'global localization converged; published current AMCL pose',
            )

    def _on_global_localization_done(self, future) -> None:
        self.global_localization_future = None
        if self.state != LocalizationState.STARTING:
            return
        try:
            future.result()
        except Exception as exc:
            self._transition(
                LocalizationState.FAILED,
                f'global localization service call failed: {exc}',
            )
            return

        self.spin_started_time = self.get_clock().now() if self.spin_in_place else None
        self.spin_completed = not self.spin_in_place
        self._transition(
            LocalizationState.LOCALIZING,
            'global localization acknowledged; waiting for AMCL convergence',
        )

    def _request_nomotion_update(self) -> None:
        if not self.nomotion_update_client.wait_for_service(timeout_sec=0.5):
            return
        self.nomotion_update_future = self.nomotion_update_client.call_async(Empty.Request())

    def _pose_is_stable(self, pose_msg: PoseWithCovarianceStamped) -> bool:
        covariance = pose_msg.pose.covariance
        x_var = covariance[0]
        y_var = covariance[7]
        yaw_var = covariance[35]
        values = (x_var, y_var, yaw_var)
        if not all(math.isfinite(value) and value >= 0.0 for value in values):
            return False
        return (
            x_var <= self.pose_covariance_xy_threshold
            and y_var <= self.pose_covariance_xy_threshold
            and yaw_var <= self.pose_covariance_yaw_threshold
        )

    def _pose_is_ready(self, now: Optional[rclpy.time.Time] = None) -> bool:
        if self.last_pose is None:
            return False
        if now is None:
            now = self.get_clock().now()
        pose_age = (now - self.last_pose_time).nanoseconds / 1_000_000_000.0
        if pose_age > self.sample_timeout_sec:
            return False
        return self._pose_is_stable(self.last_pose)

    def _mark_succeeded(self, pose_msg: PoseWithCovarianceStamped, message: str) -> None:
        self._stop_spin()
        self.result_pose_pub.publish(pose_msg)
        self._transition(LocalizationState.SUCCEEDED, message)

    def _stop_spin(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _state_summary(self) -> str:
        if self.last_pose is None:
            return f'state={self.state.value}; pose=unavailable'
        pose = self.last_pose.pose.pose
        covariance = self.last_pose.pose.covariance
        pose_age = (
            self.get_clock().now() - self.last_pose_time
        ).nanoseconds / 1_000_000_000.0
        yaw = self._yaw_from_quaternion(
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )
        return (
            f'state={self.state.value}; '
            f'x={pose.position.x:.3f}; '
            f'y={pose.position.y:.3f}; '
            f'yaw={yaw:.3f}; '
            f'cov=({covariance[0]:.4f}, {covariance[7]:.4f}, {covariance[35]:.4f}); '
            f'pose_age_sec={pose_age:.2f}; '
            f'pose_ready={self._pose_is_ready()}'
        )

    @staticmethod
    def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _transition(self, new_state: LocalizationState, message: str) -> None:
        self.state = new_state
        if new_state != LocalizationState.LOCALIZING:
            self.spin_started_time = None
            self.spin_completed = False
        self._publish_status(message)
        self.get_logger().info(self._state_summary())
        self.get_logger().info(message)

    def _publish_status(self, message: str) -> None:
        status = String()
        status.data = f'{self.state.value}: {message}'
        self.status_pub.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmclGlobalLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
