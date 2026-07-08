from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration

from amcl_global_localizer.amcl_global_localizer_node import (
    AmclGlobalLocalizer,
    LocalizationState,
)


def _make_pose(*, x_var: float = 0.1, y_var: float = 0.1, yaw_var: float = 0.1):
    pose = PoseWithCovarianceStamped()
    pose.pose.pose.orientation.w = 1.0
    pose.pose.covariance[0] = x_var
    pose.pose.covariance[7] = y_var
    pose.pose.covariance[35] = yaw_var
    return pose


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture()
def helper():
    node = AmclGlobalLocalizer()
    node.global_localization_client = MagicMock(name='global_localization_client')
    node.nomotion_update_client = MagicMock(name='nomotion_update_client')
    node.cmd_vel_pub = MagicMock(name='cmd_vel_pub')
    node.status_pub = MagicMock(name='status_pub')
    node.result_pose_pub = MagicMock(name='result_pose_pub')
    yield node
    node.destroy_node()


def test_pose_is_ready_when_covariance_small_and_pose_fresh(helper):
    helper.last_pose = _make_pose()
    helper.last_pose_time = helper.get_clock().now()

    assert helper._pose_is_ready()


def test_pose_is_not_ready_when_pose_is_stale(helper):
    helper.last_pose = _make_pose()
    helper.last_pose_time = helper.get_clock().now() - Duration(seconds=helper.sample_timeout_sec + 0.5)

    assert not helper._pose_is_ready()


def test_pose_is_not_ready_when_covariance_too_large(helper):
    helper.last_pose = _make_pose(x_var=2.0, y_var=2.0, yaw_var=2.0)
    helper.last_pose_time = helper.get_clock().now()

    assert not helper._pose_is_ready()


def test_on_amcl_pose_marks_succeeded_from_localizing_when_pose_is_ready(helper):
    helper.state = LocalizationState.LOCALIZING
    pose = _make_pose()

    helper._on_amcl_pose(pose)

    assert helper.state == LocalizationState.SUCCEEDED
    helper.result_pose_pub.publish.assert_called_once_with(pose)


def test_on_amcl_pose_keeps_localizing_when_pose_not_ready(helper):
    helper.state = LocalizationState.LOCALIZING
    pose = _make_pose(x_var=1.0, y_var=1.0, yaw_var=1.0)

    helper._on_amcl_pose(pose)

    assert helper.state == LocalizationState.LOCALIZING
    helper.result_pose_pub.publish.assert_not_called()


def test_timer_marks_succeeded_when_last_pose_becomes_ready(helper):
    helper.state = LocalizationState.LOCALIZING
    helper.last_pose = _make_pose()
    helper.last_pose_time = helper.get_clock().now()

    helper._on_timer()

    assert helper.state == LocalizationState.SUCCEEDED
    helper.result_pose_pub.publish.assert_called_once_with(helper.last_pose)


def test_state_summary_reports_pose_age_and_ready(helper):
    helper.last_pose = _make_pose()
    helper.last_pose_time = helper.get_clock().now()

    summary = helper._state_summary()

    assert 'pose_age_sec=' in summary
    assert 'pose_ready=True' in summary
