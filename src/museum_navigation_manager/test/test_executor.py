from unittest.mock import MagicMock

import pytest
import rclpy
from builtin_interfaces.msg import Time
import math

from museum_navigation_manager.executor import (
    ExecutorDispatchResult,
    MockNavigationExecutor,
    Nav2NavigationExecutor,
    create_navigation_executor,
)
from museum_navigation_manager.exhibit_lookup import ExhibitTarget
from museum_navigation_manager.localization_readiness import (
    LocalizationOutcome,
    LocalizationReadinessConfig,
)
from museum_pointing_selector.annotation_loader import ExhibitPose


class StubNode:
    pass


def test_create_mock_executor() -> None:
    executor = create_navigation_executor('mock', StubNode())

    assert isinstance(executor, MockNavigationExecutor)


def test_create_scaffold_executor_alias() -> None:
    executor = create_navigation_executor('scaffold', StubNode())

    assert isinstance(executor, MockNavigationExecutor)


def test_nav2_goal_rejection_message_is_actionable() -> None:
    events = []

    class FakeGoalHandle:
        accepted = False

    class FakeFuture:
        def result(self):
            return FakeGoalHandle()

    executor = object.__new__(Nav2NavigationExecutor)
    executor._goal_handle = None
    executor._on_goal_response(FakeFuture(), lambda event_type, message: events.append((event_type, message)))

    assert events == [
        (
            'failed',
            'navigate_to_pose goal rejected; confirm the navigation stack is active and the robot has a valid localization pose',
        )
    ]


# ----------------------------------------------------------------------
# Localization-aware Nav2 dispatch path
# ----------------------------------------------------------------------


def _build_target() -> ExhibitTarget:
    return ExhibitTarget(
        exhibit_id='exhibit_003',
        name='后母戊鼎',
        frame='map',
        pose=ExhibitPose(x=0.0, y=0.0, yaw=0.0),
        region=None,
        aliases=(),
        label='exhibit_003',
        exhibit_file='',
        greeting_text='',
        fallback_intro='',
    )


def _build_executor(readiness=None) -> Nav2NavigationExecutor:
    executor = object.__new__(Nav2NavigationExecutor)
    executor.node = MagicMock(name='node')
    executor.node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    executor.localization_readiness = readiness
    executor._goal_handle = None
    executor._action_client = MagicMock(name='action_client')
    executor._action_client.wait_for_server.return_value = True
    return executor


def test_nav2_dispatch_dispatches_immediately_when_localization_already_ready() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = True
    executor = _build_executor(readiness=readiness)
    events = []

    result = executor.dispatch(_build_target(), lambda event_type, message: events.append((event_type, message)))

    assert result.accepted is True
    assert 'nav2 goal requested' in result.message
    readiness.trigger_and_wait.assert_not_called()
    executor._action_client.send_goal_async.assert_called_once()
    goal = executor._action_client.send_goal_async.call_args.args[0]
    assert goal.pose.pose.orientation.z == pytest.approx(0.0)
    assert goal.pose.pose.orientation.w == pytest.approx(1.0)
    assert events == []


def test_nav2_dispatch_uses_target_yaw_for_goal_quaternion() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = True
    executor = _build_executor(readiness=readiness)
    events = []
    target = ExhibitTarget(
        exhibit_id='exhibit_002',
        name='三星堆金面铜人像',
        frame='map',
        pose=ExhibitPose(x=0.76, y=3.285, yaw=-1.63),
        region=None,
        aliases=(),
        label='exhibit_002',
        exhibit_file='',
        greeting_text='',
        fallback_intro='',
    )

    result = executor.dispatch(target, lambda event_type, message: events.append((event_type, message)))

    assert result.accepted is True
    goal = executor._action_client.send_goal_async.call_args.args[0]
    assert goal.pose.pose.orientation.z == pytest.approx(math.sin(-1.63 / 2.0), abs=1e-9)
    assert goal.pose.pose.orientation.w == pytest.approx(math.cos(-1.63 / 2.0), abs=1e-9)


def test_nav2_dispatch_triggers_localization_helper_when_not_ready() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = False
    executor = _build_executor(readiness=readiness)
    events = []

    result = executor.dispatch(_build_target(), lambda event_type, message: events.append((event_type, message)))

    assert result.accepted is False
    assert 'AMCL localization not ready' in result.message
    assert '2D Pose Estimate' in result.message
    readiness.trigger_and_wait.assert_not_called()
    executor._action_client.send_goal_async.assert_not_called()


def test_nav2_dispatch_emits_waiting_localization_progress_events() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = False
    executor = _build_executor(readiness=readiness)
    events = []

    result = executor.dispatch(_build_target(), lambda event_type, message: events.append((event_type, message)))

    assert result.accepted is False
    assert events == []


def test_nav2_dispatch_returns_explicit_fail_when_localization_helper_fails() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = False
    executor = _build_executor(readiness=readiness)
    events = []

    result = executor.dispatch(_build_target(), lambda event_type, message: events.append((event_type, message)))

    assert isinstance(result, ExecutorDispatchResult)
    assert result.accepted is False
    assert 'AMCL localization not ready' in result.message
    assert '2D Pose Estimate' in result.message
    assert 'covariance threshold' in result.message
    executor._action_client.send_goal_async.assert_not_called()
    assert events == []


def test_nav2_dispatch_allows_goal_when_pose_becomes_ready_even_if_helper_reports_failure() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = True
    executor = _build_executor(readiness=readiness)
    events = []

    result = executor.dispatch(
        _build_target(),
        lambda event_type, message: events.append((event_type, message)),
    )

    assert result.accepted is True
    assert 'nav2 goal requested' in result.message
    readiness.trigger_and_wait.assert_not_called()
    executor._action_client.send_goal_async.assert_called_once()
    assert events == []


def test_nav2_dispatch_returns_explicit_fail_when_helper_services_unavailable() -> None:
    readiness = MagicMock(name='readiness')
    readiness.is_ready.return_value = False
    executor = _build_executor(readiness=readiness)
    events = []

    result = executor.dispatch(_build_target(), lambda event_type, message: events.append((event_type, message)))

    assert result.accepted is False
    assert 'AMCL localization not ready' in result.message
    executor._action_client.send_goal_async.assert_not_called()
    assert events == []


def test_nav2_dispatch_skips_localization_when_readiness_is_none() -> None:
    executor = _build_executor(readiness=None)
    events = []

    result = executor.dispatch(_build_target(), lambda event_type, message: events.append((event_type, message)))

    assert result.accepted is True
    executor._action_client.send_goal_async.assert_called_once()
    assert events == []


def test_create_navigation_executor_passes_readiness_to_nav2() -> None:
    rclpy.init() if not rclpy.ok() else None
    try:
        node = rclpy.create_node('test_create_exec_with_readiness')
        readiness_cfg = LocalizationReadinessConfig(wait_for_services_timeout_sec=0.0)
        from museum_navigation_manager.localization_readiness import LocalizationReadiness

        readiness = LocalizationReadiness(node, config=readiness_cfg)
        executor = create_navigation_executor('nav2', node, localization_readiness=readiness)
        assert isinstance(executor, Nav2NavigationExecutor)
        assert executor.localization_readiness is readiness
    finally:
        if 'node' in locals():
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
