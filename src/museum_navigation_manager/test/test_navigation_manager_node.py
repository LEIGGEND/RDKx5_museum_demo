import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from museum_navigation_manager.navigation_manager_node import MuseumNavigationManager
from museum_navigation_manager.navigation_state import NavigationPhase


_WORKSPACE = Path('/root/robot_ws')
_GUIDE_CONFIG = _WORKSPACE / 'src' / 'museum_guide' / 'config' / 'museum_guide.yaml'
_SEMANTIC_MAP = _WORKSPACE / 'src' / 'museum_pointing_selector' / 'config' / 'semantic_map_museum_map_v5.yaml'


class StubPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture()
def manager_node() -> MuseumNavigationManager:
    node = MuseumNavigationManager(
        parameter_overrides=[
            Parameter('guide_config_file', value=str(_GUIDE_CONFIG)),
            Parameter('semantic_map_file', value=str(_SEMANTIC_MAP)),
            Parameter('nav_share_dir', value='/tmp/not-installed-nav'),
            Parameter('soft_arrival_xy_tolerance', value=0.35),
        ]
    )
    node.status_pub = StubPublisher()
    node.status_summary_pub = StubPublisher()
    node.arrival_event_pub = StubPublisher()
    node.active_target_pub = StubPublisher()
    yield node
    node.destroy_node()


def _last_status_payload(node: MuseumNavigationManager) -> dict:
    assert node.status_pub.messages
    return json.loads(node.status_pub.messages[-1].data)


def _last_arrival_event(node: MuseumNavigationManager) -> dict:
    assert node.arrival_event_pub.messages
    return json.loads(node.arrival_event_pub.messages[-1].data)


def _pose_stub(*, x: float, y: float, yaw: float = 0.0):
    return SimpleNamespace(
        is_ready=lambda: True,
        current_pose_info=lambda: {
            'frame_id': 'map',
            'x': x,
            'y': y,
            'yaw': yaw,
            'age_sec': 0.1,
        },
        last_pose_summary=lambda: 'age=0.10s cov=(0.1,0.1,0.1) tf=map->odom:ready tf_age=0.10s',
        pose_age_sec=lambda: 0.1,
        transform_age_sec=lambda: 0.1,
    )


def _target_pose_stub(
    node: MuseumNavigationManager,
    exhibit_id: str,
    *,
    yaw: float = 0.0,
    dx: float = 0.0,
    dy: float = 0.0,
):
    target = node.catalog.get_by_id(exhibit_id)
    assert target is not None
    return _pose_stub(
        x=float(target.pose.x) + dx,
        y=float(target.pose.y) + dy,
        yaw=yaw,
    )


def test_go_to_exhibit_resolves_alias_and_moves(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='带我去后母戊鼎'))

    payload = _last_status_payload(manager_node)

    assert payload['phase'] == NavigationPhase.MOVING.value
    assert payload['mode'] == 'GUIDANCE'
    assert payload['active_exhibit_id'] == 'exhibit_003'
    assert payload['active_target_name'] == '后母戊鼎'
    assert payload['target_frame'] == 'map'
    assert payload['target_x'] is not None
    assert payload['target_y'] is not None
    assert payload['runtime_ready'] is False
    assert manager_node.active_target_pub.messages[-1].data == 'exhibit_003'


def test_go_to_exhibit_rejects_unknown_request(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='带我去洗手间'))

    payload = _last_status_payload(manager_node)

    assert payload['phase'] == NavigationPhase.FAILED.value
    assert payload['active_exhibit_id'] is None
    assert 'unknown exhibit request' in payload['message']


def test_start_cruise_and_mock_arrive_publish_arrival_event(manager_node: MuseumNavigationManager) -> None:
    response = manager_node._on_start_cruise(Trigger.Request(), Trigger.Response())

    assert response.success is True
    first_payload = _last_status_payload(manager_node)
    assert first_payload['phase'] == NavigationPhase.MOVING.value
    assert first_payload['active_exhibit_id'] == 'exhibit_001'

    arrive_response = manager_node._on_mock_arrive(Trigger.Request(), Trigger.Response())

    assert arrive_response.success is True
    second_payload = _last_status_payload(manager_node)
    assert second_payload['phase'] == NavigationPhase.ARRIVED.value
    assert second_payload['active_exhibit_id'] == 'exhibit_001'
    assert second_payload['completed_route_ids'] == ['exhibit_001']
    assert second_payload['can_resume_cruise'] is True
    assert _last_arrival_event(manager_node)['exhibit_id'] == 'exhibit_001'


def test_auto_resume_waits_for_tts_and_dialog_completion(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_start_cruise(Trigger.Request(), Trigger.Response())
    manager_node._on_mock_arrive(Trigger.Request(), Trigger.Response())

    arrived_payload = _last_status_payload(manager_node)
    assert arrived_payload['phase'] == NavigationPhase.ARRIVED.value
    assert arrived_payload['waiting_for_guide_completion'] is True

    manager_node._on_guide_tts_busy(Bool(data=True))
    manager_node._on_guide_dialog_active(Bool(data=True))
    manager_node._on_guide_tts_busy(Bool(data=False))

    still_arrived = _last_status_payload(manager_node)
    assert still_arrived['phase'] == NavigationPhase.ARRIVED.value
    assert still_arrived['active_exhibit_id'] == 'exhibit_001'

    manager_node._on_guide_dialog_active(Bool(data=False))

    resumed_payload = _last_status_payload(manager_node)
    assert resumed_payload['phase'] == NavigationPhase.MOVING.value
    assert resumed_payload['active_exhibit_id'] == 'exhibit_002'
    assert resumed_payload['waiting_for_guide_completion'] is False


def test_false_tts_idle_without_busy_does_not_resume(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_start_cruise(Trigger.Request(), Trigger.Response())
    manager_node._on_mock_arrive(Trigger.Request(), Trigger.Response())

    manager_node._on_guide_tts_busy(Bool(data=False))
    manager_node._on_guide_dialog_active(Bool(data=False))

    payload = _last_status_payload(manager_node)
    assert payload['phase'] == NavigationPhase.ARRIVED.value
    assert payload['active_exhibit_id'] == 'exhibit_001'


def test_cancel_and_reset_publish_terminal_states(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='exhibit_002'))

    cancel_response = manager_node._on_cancel(Trigger.Request(), Trigger.Response())
    assert cancel_response.success is True
    cancelled_payload = _last_status_payload(manager_node)
    assert cancelled_payload['phase'] == NavigationPhase.CANCELLED.value

    reset_response = manager_node._on_reset(Trigger.Request(), Trigger.Response())
    assert reset_response.success is True
    reset_payload = _last_status_payload(manager_node)
    assert reset_payload['phase'] == NavigationPhase.IDLE.value
    assert reset_payload['active_exhibit_id'] is None


def test_duplicate_go_to_exhibit_request_keeps_current_state(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='exhibit_002'))
    dispatched_count = len(manager_node.status_pub.messages)

    manager_node._on_go_to_exhibit(String(data='exhibit_002'))

    payload = _last_status_payload(manager_node)
    assert payload['phase'] == NavigationPhase.MOVING.value
    assert payload['active_exhibit_id'] == 'exhibit_002'
    assert len(manager_node.status_pub.messages) == dispatched_count + 1


def test_arrived_event_uses_xy_only_validation(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='exhibit_001'))
    manager_node.localization_readiness = _target_pose_stub(
        manager_node,
        'exhibit_001',
        yaw=1.57,
    )

    manager_node._on_executor_event('exhibit_001', manager_node._active_goal_generation, 'arrived', 'navigate_to_pose succeeded')

    payload = _last_status_payload(manager_node)
    assert payload['phase'] == NavigationPhase.ARRIVED.value
    assert payload['arrival_validated'] is True
    assert payload['arrival_kind'] == 'hard'
    assert _last_arrival_event(manager_node)['arrival_kind'] == 'hard'


def test_soft_arrival_can_complete_moving_goal(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='exhibit_002'))
    manager_node.localization_readiness = _target_pose_stub(
        manager_node,
        'exhibit_002',
        dx=0.05,
        dy=0.05,
    )

    manager_node._publish_current_status()

    payload = _last_status_payload(manager_node)
    assert payload['phase'] == NavigationPhase.ARRIVED.value
    assert payload['arrival_kind'] == 'soft'
    assert _last_arrival_event(manager_node)['arrival_kind'] == 'soft'
    assert _last_arrival_event(manager_node)['exhibit_id'] == 'exhibit_002'


def test_soft_arrival_can_upgrade_failed_goal_to_arrived(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='exhibit_002'))
    manager_node.localization_readiness = _target_pose_stub(
        manager_node,
        'exhibit_002',
        dx=0.05,
        dy=0.05,
    )

    manager_node._on_executor_event(
        'exhibit_002',
        manager_node._active_goal_generation,
        'failed',
        'navigate_to_pose ended with status 6',
    )
    failed_payload = _last_status_payload(manager_node)
    assert failed_payload['phase'] == NavigationPhase.FAILED.value

    manager_node._publish_current_status()

    payload = _last_status_payload(manager_node)
    assert payload['phase'] == NavigationPhase.ARRIVED.value
    assert payload['arrival_kind'] == 'soft'


def test_stale_executor_event_is_ignored(manager_node: MuseumNavigationManager) -> None:
    manager_node._on_go_to_exhibit(String(data='exhibit_002'))
    active_generation = manager_node._active_goal_generation
    initial_count = len(manager_node.status_pub.messages)

    manager_node._on_go_to_exhibit(String(data='exhibit_001'))
    manager_node._on_executor_event('exhibit_002', active_generation, 'arrived', 'navigate_to_pose succeeded')

    payload = _last_status_payload(manager_node)
    assert payload['active_exhibit_id'] == 'exhibit_001'
    assert payload['phase'] == NavigationPhase.MOVING.value
    assert len(manager_node.status_pub.messages) == initial_count + 2
