from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from .exhibit_lookup import ExhibitTarget
from .localization_readiness import LocalizationReadiness


@dataclass(frozen=True)
class ExecutorDispatchResult:
    accepted: bool
    message: str


class MockNavigationExecutor:
    executor_type = 'mock'

    def __init__(self, node) -> None:
        self.node = node

    def dispatch(self, target: ExhibitTarget, status_callback) -> ExecutorDispatchResult:
        del target, status_callback
        return ExecutorDispatchResult(True, 'mock executor accepted target')

    def cancel(self) -> None:
        return None


class Nav2NavigationExecutor:
    executor_type = 'nav2'

    def __init__(
        self,
        node,
        localization_readiness: Optional[LocalizationReadiness] = None,
    ) -> None:
        self.node = node
        self.localization_readiness = localization_readiness
        self._action_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None

    def dispatch(self, target: ExhibitTarget, status_callback) -> ExecutorDispatchResult:
        if not self._action_client.wait_for_server(timeout_sec=1.0):
            return ExecutorDispatchResult(
                False,
                'navigate_to_pose action server unavailable; start originbot navigation and confirm Nav2 is active',
            )

        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:
                pass

        if self.localization_readiness is not None:
            readiness_ok, readiness_message = self._ensure_localization_ready(
                status_callback
            )
            if not readiness_ok:
                return ExecutorDispatchResult(False, readiness_message)

        pose = PoseStamped()
        pose.header.frame_id = target.frame
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = target.pose.x
        pose.pose.position.y = target.pose.y
        pose.pose.position.z = 0.0
        yaw = float(target.pose.yaw) if target.pose.yaw is not None else 0.0
        half_yaw = yaw / 2.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        send_future = self._action_client.send_goal_async(goal)
        send_future.add_done_callback(
            lambda future: self._on_goal_response(future, status_callback)
        )
        return ExecutorDispatchResult(True, f'nav2 goal requested for {target.exhibit_id}')

    def _ensure_localization_ready(self, status_callback) -> tuple[bool, str]:
        readiness = self.localization_readiness
        if readiness is None:
            return True, ''

        if readiness.is_ready():
            return True, 'amcl localization already ready'
        return False, (
            'navigate_to_pose not dispatched: AMCL localization not ready. '
            'Current pose is missing, stale, or above covariance threshold; '
            'please set the initial pose via 2D Pose Estimate in RViz or wait '
            'for AMCL pose covariance to settle before retrying.'
        )

    def _on_goal_response(self, future, status_callback) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            status_callback('failed', f'nav2 goal submission failed: {exc}')
            return
        if goal_handle is None or not goal_handle.accepted:
            status_callback(
                'failed',
                'navigate_to_pose goal rejected; confirm the navigation stack is active and the robot has a valid localization pose',
            )
            return

        self._goal_handle = goal_handle
        status_callback('accepted', 'navigate_to_pose goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda done_future: self._on_result(done_future, status_callback)
        )

    def _on_result(self, future, status_callback) -> None:
        self._goal_handle = None
        try:
            result = future.result()
        except Exception as exc:
            status_callback('failed', f'navigate_to_pose result failed: {exc}')
            return

        status = getattr(result, 'status', None)
        if status == 4:
            status_callback('arrived', 'navigate_to_pose succeeded')
            return
        if status == 5:
            status_callback('cancelled', 'navigate_to_pose cancelled')
            return
        status_callback('failed', f'navigate_to_pose ended with status {status}')

    def cancel(self) -> None:
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()


def create_navigation_executor(
    executor_type: str,
    node,
    localization_readiness: Optional[LocalizationReadiness] = None,
):
    normalized = executor_type.strip().lower()
    if normalized == 'nav2':
        return Nav2NavigationExecutor(node, localization_readiness=localization_readiness)
    if normalized in ('mock', 'scaffold'):
        return MockNavigationExecutor(node)
    raise ValueError(f'unsupported executor_type: {executor_type}')
