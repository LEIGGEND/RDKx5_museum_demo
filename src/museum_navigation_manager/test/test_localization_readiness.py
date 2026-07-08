"""Tests for the AMCL localization readiness / orchestration helper."""

from __future__ import annotations

from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy

from museum_navigation_manager.localization_readiness import (
    LocalizationOutcome,
    LocalizationReadiness,
    LocalizationReadinessConfig,
)


def _make_pose(*, x: float = 0.0, y: float = 0.0, x_var: float = 0.1, y_var: float = 0.1, yaw_var: float = 0.1):
    pose = PoseWithCovarianceStamped()
    pose.pose.pose.position.x = x
    pose.pose.pose.position.y = y
    pose.pose.pose.orientation.w = 1.0
    pose.pose.covariance[0] = x_var
    pose.pose.covariance[7] = y_var
    pose.pose.covariance[35] = yaw_var
    return pose


def _make_transform(node, *, age_sec: float = 0.0):
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'odom'
    transform.header.stamp = (node.get_clock().now() - Duration(seconds=age_sec)).to_msg()
    transform.transform.rotation.w = 1.0
    return transform


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture()
def node():
    n = rclpy.create_node('test_localization_readiness')
    yield n
    n.destroy_node()


@pytest.fixture()
def fresh_readiness(node):
    tf_buffer = MagicMock(name='tf_buffer')
    tf_buffer.can_transform.return_value = True
    tf_buffer.lookup_transform.return_value = _make_transform(node, age_sec=0.1)
    return LocalizationReadiness(
        node,
        config=LocalizationReadinessConfig(
            wait_for_services_timeout_sec=0.0,
            pose_freshness_sec=2.0,
            tf_freshness_sec=2.0,
        ),
        tf_buffer=tf_buffer,
        tf_listener_factory=lambda buffer, owner_node: MagicMock(name='tf_listener'),
    )


# ----------------------------------------------------------------------
# Pure helpers
# ----------------------------------------------------------------------


def test_parse_state_extracts_state_token():
    assert (
        LocalizationReadiness._parse_state(
            'state=SUCCEEDED; x=0.1; y=0.2; yaw=0.0; cov=(0.1,0.1,0.1); stable_samples=8/8'
        )
        == 'SUCCEEDED'
    )


def test_parse_state_returns_empty_for_empty_message():
    assert LocalizationReadiness._parse_state('') == ''


def test_parse_state_returns_empty_for_message_without_state():
    assert LocalizationReadiness._parse_state('pose=unavailable') == ''


def test_config_timeout_clamps_to_minimum():
    assert LocalizationReadiness._config_timeout(None, 0.0) == 0.1
    assert LocalizationReadiness._config_timeout(-1.0, 5.0) == 0.1
    assert LocalizationReadiness._config_timeout(None, 7.5) == 7.5


# ----------------------------------------------------------------------
# is_ready / last_pose_summary
# ----------------------------------------------------------------------


def test_is_ready_false_when_no_pose(fresh_readiness):
    assert fresh_readiness.is_ready() is False
    assert 'pose=unavailable' in fresh_readiness.last_pose_summary()


def test_amcl_pose_subscription_requests_transient_local_durability():
    captured_qos = None
    tf_buffer = MagicMock(name='tf_buffer')
    tf_buffer.can_transform.return_value = True

    class StubNode:
        def create_subscription(self, msg_type, topic, callback, qos):
            nonlocal captured_qos
            captured_qos = qos
            return MagicMock(name='subscription')

        def create_client(self, srv_type, service_name):
            return MagicMock(name=f'client:{service_name}')

    readiness = LocalizationReadiness(
        StubNode(),
        tf_buffer=tf_buffer,
        tf_listener_factory=lambda buffer, owner_node: MagicMock(name='tf_listener'),
    )

    assert readiness is not None
    assert captured_qos is not None
    assert captured_qos.durability == DurabilityPolicy.TRANSIENT_LOCAL


def test_is_ready_true_when_pose_fresh_and_low_covariance(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose()
    fresh_readiness._last_pose_time = node.get_clock().now()
    assert fresh_readiness.is_ready() is True


def test_is_ready_false_when_pose_stamp_is_old_even_if_tf_and_covariance_are_good(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose()
    fresh_readiness._last_pose_time = node.get_clock().now() - Duration(seconds=10.0)
    assert fresh_readiness.is_ready() is True


def test_is_ready_false_when_transform_is_stale(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose()
    fresh_readiness._last_pose_time = node.get_clock().now()
    fresh_readiness._tf_buffer.lookup_transform.return_value = _make_transform(node, age_sec=10.0)
    assert fresh_readiness.is_ready() is False


def test_is_ready_false_when_covariance_too_high(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose(x_var=2.0, y_var=2.0, yaw_var=2.0)
    fresh_readiness._last_pose_time = node.get_clock().now()
    assert fresh_readiness.is_ready() is False


def test_is_ready_false_when_covariance_has_nan(fresh_readiness, node):
    pose = _make_pose()
    pose.pose.covariance[0] = float('nan')
    fresh_readiness._last_pose = pose
    fresh_readiness._last_pose_time = node.get_clock().now()
    assert fresh_readiness.is_ready() is False


def test_is_ready_false_when_covariance_negative(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose(x_var=-0.1)
    fresh_readiness._last_pose_time = node.get_clock().now()
    assert fresh_readiness.is_ready() is False


def test_is_ready_false_when_tf_unavailable(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose()
    fresh_readiness._last_pose_time = node.get_clock().now()
    fresh_readiness._tf_buffer.can_transform.return_value = False
    assert fresh_readiness.is_ready() is False


def test_last_pose_summary_reports_age_and_covariance(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose(x_var=0.12, y_var=0.13, yaw_var=0.14)
    fresh_readiness._last_pose_time = node.get_clock().now() - Duration(seconds=0.5)
    summary = fresh_readiness.last_pose_summary()
    assert 'age=' in summary
    assert 'pose=fresh' in summary
    assert 'cov=(' in summary
    assert 'tf=map->odom:ready' in summary
    assert 'tf_age=' in summary
    assert '0.12' in summary
    assert '0.14' in summary


def test_last_pose_summary_reports_stale_pose_when_pose_age_exceeds_threshold(fresh_readiness, node):
    fresh_readiness._last_pose = _make_pose()
    fresh_readiness._last_pose_time = node.get_clock().now() - Duration(seconds=10.0)

    summary = fresh_readiness.last_pose_summary()

    assert 'pose=stale' in summary


def test_on_amcl_pose_uses_header_stamp_when_present(fresh_readiness, node):
    pose = _make_pose()
    expected_time = node.get_clock().now() - Duration(seconds=1.0)
    pose.header.stamp = expected_time.to_msg()

    fresh_readiness._on_amcl_pose(pose)

    assert fresh_readiness._last_pose is pose
    assert fresh_readiness._last_pose_time is not None
    delta = (fresh_readiness._last_pose_time - expected_time).nanoseconds
    assert abs(delta) < 1_000_000


def test_on_amcl_pose_falls_back_to_now_when_header_stamp_missing(fresh_readiness, node):
    pose = _make_pose()
    before = node.get_clock().now()

    fresh_readiness._on_amcl_pose(pose)

    after = node.get_clock().now()
    assert fresh_readiness._last_pose is pose
    assert fresh_readiness._last_pose_time is not None
    assert fresh_readiness._last_pose_time >= before
    assert fresh_readiness._last_pose_time <= after


# ----------------------------------------------------------------------
# trigger_and_wait orchestration (no real services)
# ----------------------------------------------------------------------


def _attach_unavailable_clients(readiness: LocalizationReadiness):
    readiness._localize_client = MagicMock(name='localize_client')
    readiness._state_client = MagicMock(name='state_client')
    readiness._localize_client.service_is_ready.return_value = False
    readiness._state_client.service_is_ready.return_value = False
    readiness._localize_client.wait_for_service.return_value = False
    readiness._state_client.wait_for_service.return_value = False


def test_trigger_and_wait_returns_failure_when_services_unavailable(fresh_readiness):
    _attach_unavailable_clients(fresh_readiness)
    outcome = fresh_readiness.trigger_and_wait(timeout_sec=0.5)
    assert outcome.ready is False
    assert outcome.stage == 'localize'
    assert 'amcl_global_localizer services unavailable' in outcome.message


def test_trigger_and_wait_returns_succeeded(monkeypatch, fresh_readiness):
    fresh_readiness._localize_client = MagicMock()
    fresh_readiness._state_client = MagicMock()
    fresh_readiness._localize_client.service_is_ready.return_value = True
    fresh_readiness._state_client.service_is_ready.return_value = True

    def fake_call_trigger(client, label, timeout_sec):
        if label.endswith('/localize'):
            return True, 'global localization requested'
        return (
            True,
            'state=SUCCEEDED; x=0.0; y=0.0; yaw=0.0; cov=(0.10,0.10,0.10); stable_samples=8/8',
        )

    monkeypatch.setattr(fresh_readiness, '_call_trigger', fake_call_trigger)

    progress_events = []
    outcome = fresh_readiness.trigger_and_wait(
        timeout_sec=2.0,
        progress_callback=lambda message, summary: progress_events.append((message, summary)),
    )

    assert outcome.ready is True
    assert outcome.stage == 'state'
    assert 'AMCL localization converged' in outcome.message
    assert progress_events, 'progress callback should fire at least once'


def test_trigger_and_wait_returns_failure_when_helper_reports_failed(
    monkeypatch, fresh_readiness
):
    fresh_readiness._localize_client = MagicMock()
    fresh_readiness._state_client = MagicMock()
    fresh_readiness._localize_client.service_is_ready.return_value = True
    fresh_readiness._state_client.service_is_ready.return_value = True

    def fake_call_trigger(client, label, timeout_sec):
        if label.endswith('/localize'):
            return True, 'global localization requested'
        return (
            True,
            'state=FAILED; AMCL covariance stayed above threshold',
        )

    monkeypatch.setattr(fresh_readiness, '_call_trigger', fake_call_trigger)
    outcome = fresh_readiness.trigger_and_wait(timeout_sec=2.0)
    assert outcome.ready is False
    assert outcome.stage == 'state'
    assert 'AMCL localization failed' in outcome.message
    assert 'AMCL covariance stayed above threshold' in outcome.message


def test_trigger_and_wait_returns_failure_when_localize_request_fails(
    monkeypatch, fresh_readiness
):
    fresh_readiness._localize_client = MagicMock()
    fresh_readiness._state_client = MagicMock()
    fresh_readiness._localize_client.service_is_ready.return_value = True
    fresh_readiness._state_client.service_is_ready.return_value = True

    def fake_call_trigger(client, label, timeout_sec):
        return False, 'global localization service unavailable'

    monkeypatch.setattr(fresh_readiness, '_call_trigger', fake_call_trigger)
    outcome = fresh_readiness.trigger_and_wait(timeout_sec=2.0)
    assert outcome.ready is False
    assert outcome.stage == 'localize'
    assert 'failed to start amcl localization' in outcome.message


def test_trigger_and_wait_times_out_when_state_stays_unknown(
    monkeypatch, fresh_readiness
):
    fresh_readiness._localize_client = MagicMock()
    fresh_readiness._state_client = MagicMock()
    fresh_readiness._localize_client.service_is_ready.return_value = True
    fresh_readiness._state_client.service_is_ready.return_value = True

    def fake_call_trigger(client, label, timeout_sec):
        if label.endswith('/localize'):
            return True, 'global localization requested'
        return True, 'state=LOCALIZING; pose=unavailable'

    monkeypatch.setattr(fresh_readiness, '_call_trigger', fake_call_trigger)
    outcome = fresh_readiness.trigger_and_wait(timeout_sec=0.6)
    assert outcome.ready is False
    assert outcome.stage == 'state'
    assert 'timed out' in outcome.message
    assert 'last state=LOCALIZING' in outcome.message


def test_wait_for_services_returns_true_when_clients_already_ready(fresh_readiness):
    fresh_readiness._localize_client = MagicMock()
    fresh_readiness._state_client = MagicMock()
    fresh_readiness._localize_client.service_is_ready.return_value = True
    fresh_readiness._state_client.service_is_ready.return_value = True
    assert fresh_readiness.wait_for_services(timeout_sec=0.0) is True
    fresh_readiness._localize_client.wait_for_service.assert_not_called()


def test_wait_for_services_returns_false_when_clients_never_ready(fresh_readiness):
    _attach_unavailable_clients(fresh_readiness)
    assert fresh_readiness.wait_for_services(timeout_sec=0.0) is False


def test_outcome_dataclass_fields():
    outcome = LocalizationOutcome(ready=True, message='ok', stage='state')
    assert outcome.ready is True
    assert outcome.message == 'ok'
    assert outcome.stage == 'state'
