from __future__ import annotations

import math
import json
import struct
import sys
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image

_PKG_SRC = Path(__file__).resolve().parents[1] / 'museum_pointing_selector'
if str(_PKG_SRC.parent) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC.parent))

from museum_pointing_selector.annotation_loader import ExhibitAnnotation, ExhibitRegion  # noqa: E402
from museum_pointing_selector.museum_pointing_selector_node import MuseumPointingSelector  # noqa: E402
from museum_pointing_selector import museum_pointing_selector_node as selector_node_module  # noqa: E402
from museum_pointing_selector.pointing_debug_state import PointingDebugState  # noqa: E402
from museum_pointing_selector.pointing_selection_state import PointingSelectionState  # noqa: E402
from museum_pointing_selector.stability_gate import StabilityGate  # noqa: E402
from std_msgs.msg import String as StringMsg  # noqa: E402


class FakeClock:
    _NS_PER_SEC: int = 1_000_000_000

    def __init__(self, start: float = 0.0) -> None:
        self._ns = int(round(start * self._NS_PER_SEC))

    def __call__(self) -> float:
        return self._ns / self._NS_PER_SEC

    def advance(self, seconds: float) -> None:
        self._ns += int(round(seconds * self._NS_PER_SEC))


class StubPublisher:
    def __init__(self) -> None:
        self.messages: list[str] = []

    def publish(self, msg) -> None:
        self.messages.append(msg.data)


class StubMarkerPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


class FakeBuffer:
    def __init__(self, *, available: bool, transform: TransformStamped | None = None) -> None:
        self.available = available
        self.transform = transform or make_transform()
        self.raise_future_extrapolation_once = False
        self.lookup_calls = 0

    def can_transform(self, target_frame, source_frame, time, timeout):
        return self.available

    def lookup_transform(self, target_frame, source_frame, time):
        self.lookup_calls += 1
        if not self.available:
            raise RuntimeError('transform unavailable')
        if self.raise_future_extrapolation_once and self.lookup_calls == 1:
            raise RuntimeError(
                'Lookup would require extrapolation into the future. '
                'Requested time 4.0 but the latest data is at time 1.0'
            )
        return self.transform


class FakePoint:
    def __init__(self, point_type: str, xyz: tuple[float, float, float]) -> None:
        self.type = point_type
        self.point = type('XYZ', (), {'x': xyz[0], 'y': xyz[1], 'z': xyz[2]})()


class FakeTarget:
    def __init__(self, points: list[FakePoint]) -> None:
        self.points = points
        self.rois = []


class FakePointArray:
    def __init__(self, point_type: str, points: list[tuple[float, float, float]]) -> None:
        self.type = point_type
        self.point = [type('XYZ', (), {'x': xyz[0], 'y': xyz[1], 'z': xyz[2]})() for xyz in points]


class FakeRect:
    def __init__(self, x_offset: int, y_offset: int, width: int, height: int) -> None:
        self.x_offset = x_offset
        self.y_offset = y_offset
        self.width = width
        self.height = height


class FakeRoi:
    def __init__(self, roi_type: str, rect: FakeRect) -> None:
        self.type = roi_type
        self.rect = rect


class FakeStamp:
    def __init__(self, sec: int = 0, nanosec: int = 0) -> None:
        self.sec = sec
        self.nanosec = nanosec


class FakeHeader:
    def __init__(self, sec: int = 0, nanosec: int = 0) -> None:
        self.stamp = FakeStamp(sec=sec, nanosec=nanosec)


class FakePerceptionTargets:
    def __init__(self, targets: list[FakeTarget], *, sec: int = 0, nanosec: int = 0) -> None:
        self.targets = targets
        self.header = FakeHeader(sec=sec, nanosec=nanosec)


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def make_transform(
    *,
    translation: tuple[float, float, float] = (0.0, 0.0, 0.0),
    yaw_rad: float = 0.0,
) -> TransformStamped:
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'camera_link'
    transform.transform.translation.x = float(translation[0])
    transform.transform.translation.y = float(translation[1])
    transform.transform.translation.z = float(translation[2])
    transform.transform.rotation.z = math.sin(yaw_rad / 2.0)
    transform.transform.rotation.w = math.cos(yaw_rad / 2.0)
    return transform


def make_region_exhibit(
    exhibit_id: str,
    *,
    x_min: float,
    y_min: float,
    x_max: float,
    y_max: float,
) -> ExhibitAnnotation:
    return ExhibitAnnotation(
        id=exhibit_id,
        frame='map',
        label=exhibit_id,
        region=ExhibitRegion(x_min=x_min, y_min=y_min, x_max=x_max, y_max=y_max),
        pose=None,
        aliases=[],
    )


def make_pointing_msg() -> FakePerceptionTargets:
    return FakePerceptionTargets(
        [
            FakeTarget(
                [
                    FakePoint('left_shoulder', (0.0, 0.0, 1.2)),
                    FakePoint('left_elbow', (0.4, 0.0, 1.2)),
                    FakePoint('left_wrist', (0.8, 0.0, 1.2)),
                    FakePoint('left_hand', (1.0, 0.0, 1.2)),
                ]
            )
        ],
        sec=1,
    )


def make_body_kps_msg() -> FakePerceptionTargets:
    body_points = [(0.0, 0.0, 0.0)] * 19
    body_points[5] = (0.0, 0.0, 1.2)
    body_points[7] = (0.4, 0.0, 1.2)
    body_points[9] = (0.8, 0.0, 1.2)
    body_points[17] = (1.0, 0.0, 1.2)
    target = FakeTarget([FakePointArray('body_kps', body_points)])
    target.rois = [
        FakeRoi('body', FakeRect(100, 100, 200, 300)),
        FakeRoi('hand', FakeRect(80, 140, 30, 30)),
    ]
    return FakePerceptionTargets([target], sec=1)


def make_body_and_hand_kps_msg() -> FakePerceptionTargets:
    body_points = [(0.0, 0.0, 0.0)] * 19
    body_points[5] = (0.0, 0.0, 1.2)
    body_points[7] = (0.4, 0.0, 1.2)
    body_points[9] = (0.8, 0.0, 1.2)
    body_points[17] = (1.0, 0.0, 1.2)
    hand_points = [(0.0, 0.0, 0.0)] * 21
    hand_points[0] = (1.0, 0.0, 1.2)
    hand_points[5] = (1.02, 0.0, 1.21)
    hand_points[6] = (1.06, 0.0, 1.23)
    hand_points[8] = (1.14, 0.0, 1.27)
    target = FakeTarget([
        FakePointArray('body_kps', body_points),
        FakePointArray('hand_kps', hand_points),
    ])
    target.rois = [
        FakeRoi('body', FakeRect(100, 100, 200, 300)),
        FakeRoi('hand', FakeRect(80, 140, 30, 30)),
    ]
    return FakePerceptionTargets([target], sec=1)


def make_2d_pointing_msg() -> FakePerceptionTargets:
    return FakePerceptionTargets(
        [
            FakeTarget(
                [
                    FakePoint('left_shoulder', (0.0, 0.0, 0.0)),
                    FakePoint('left_elbow', (4.0, 0.0, 0.0)),
                    FakePoint('left_wrist', (8.0, 0.0, 0.0)),
                    FakePoint('left_hand', (10.0, 0.0, 0.0)),
                ]
            )
        ],
        sec=1,
    )


def make_non_metric_pointing_msg() -> FakePerceptionTargets:
    return FakePerceptionTargets(
        [
            FakeTarget(
                [
                    FakePoint('left_shoulder', (-380.0, 1050.0, 445.0)),
                    FakePoint('left_elbow', (-379.5, 1052.0, 445.0)),
                    FakePoint('left_wrist', (-379.0, 1054.0, 445.0)),
                    FakePoint('left_hand', (-378.5, 1057.0, 445.0)),
                ]
            )
        ],
        sec=1,
    )


def make_node(
    monkeypatch: pytest.MonkeyPatch,
    *,
    tf_available: bool = True,
    transform: TransformStamped | None = None,
    enable_pointing: bool = True,
) -> tuple[MuseumPointingSelector, StubPublisher, StubPublisher]:
    fake_buffer = FakeBuffer(available=tf_available, transform=transform)
    monkeypatch.setattr(selector_node_module, 'Buffer', lambda: fake_buffer)
    monkeypatch.setattr(selector_node_module, 'TransformListener', lambda *args, **kwargs: object())
    node = MuseumPointingSelector(
        parameter_overrides=[
            Parameter('enable_pointing', Parameter.Type.BOOL, enable_pointing),
            Parameter('tf_recheck_period_sec', Parameter.Type.DOUBLE, 60.0),
            Parameter('debug_min_publish_interval_sec', Parameter.Type.DOUBLE, 0.0),
        ]
    )
    debug_publisher = StubPublisher()
    selection_publisher = StubPublisher()
    sign_publisher = StubPublisher()
    node._debug_publisher = debug_publisher
    node._selection_publisher = selection_publisher
    node._sign_publisher = sign_publisher
    node._test_selection_publisher = selection_publisher
    return node, debug_publisher, sign_publisher


def test_perception_candidate_publishes_debug_and_stable_sign(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._device_state = 'ARRIVED'
        node._device_state_valid = True
        node._annotations = [
            make_region_exhibit('exhibit_002', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]
        clock = FakeClock()
        node._gate = StabilityGate(hold_window_sec=0.1, clock=clock)

        msg = make_pointing_msg()
        node._on_perception(msg)
        assert sign_publisher.messages == []
        first = PointingDebugState.from_json(debug_publisher.messages[-1])
        first_selection = PointingSelectionState.from_json(node._test_selection_publisher.messages[-1])
        assert first.state == 'CANDIDATE'
        assert first.exhibit_id == 'exhibit_002'
        assert first_selection.state == 'CANDIDATE'
        assert first_selection.selected_exhibit_id == 'exhibit_002'

        clock.advance(0.11)
        node._on_perception(msg)
        assert sign_publisher.messages == ['EXHIBIT:exhibit_002']
        confirmed_selection = PointingSelectionState.from_json(node._test_selection_publisher.messages[-1])
        assert confirmed_selection.state == 'CONFIRMED'
        assert confirmed_selection.selected_exhibit_id == 'exhibit_002'
    finally:
        node.destroy_node()
def test_device_state_moving_blocks_stable_sign(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._device_state = 'MOVING'
        node._device_state_valid = True
        node._annotations = [
            make_region_exhibit('exhibit_002', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]
        clock = FakeClock()
        node._gate = StabilityGate(hold_window_sec=0.1, clock=clock)

        msg = make_pointing_msg()
        node._on_perception(msg)
        clock.advance(0.11)
        node._on_perception(msg)

        assert PointingDebugState.from_json(debug_publisher.messages[-1]).state == 'CANDIDATE'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_device_state_idle_allows_stable_sign(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._device_state = 'IDLE'
        node._device_state_valid = True
        node._annotations = [
            make_region_exhibit('exhibit_002', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]
        clock = FakeClock()
        node._gate = StabilityGate(hold_window_sec=0.1, clock=clock)

        msg = make_pointing_msg()
        node._on_perception(msg)
        assert sign_publisher.messages == []
        first = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert first.state == 'CANDIDATE'
        assert first.exhibit_id == 'exhibit_002'
        first_selection = PointingSelectionState.from_json(node._test_selection_publisher.messages[-1])
        assert first_selection.state == 'CANDIDATE'
        assert first_selection.selected_exhibit_id == 'exhibit_002'

        clock.advance(0.11)
        node._on_perception(msg)
        assert sign_publisher.messages == ['EXHIBIT:exhibit_002']
        confirmed_selection = PointingSelectionState.from_json(node._test_selection_publisher.messages[-1])
        assert confirmed_selection.state == 'CONFIRMED'
        assert confirmed_selection.selected_exhibit_id == 'exhibit_002'
    finally:
        node.destroy_node()


def test_ambiguous_selection_publishes_no_result_debug_and_no_sign(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._device_state = 'ARRIVED'
        node._device_state_valid = True
        node._annotations = [
            make_region_exhibit('exhibit_001', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
            make_region_exhibit('exhibit_002', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]

        node._on_perception(make_pointing_msg())

        debug_state = PointingDebugState.from_json(debug_publisher.messages[-1])
        selection_state = PointingSelectionState.from_json(node._test_selection_publisher.messages[-1])
        assert debug_state.state == 'NO_RESULT'
        assert debug_state.reason == 'ambiguous_exhibit_hit'
        assert selection_state.state == 'AMBIGUOUS'
        assert len(selection_state.candidates) == 2
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_device_state_callback_allows_arrived_and_speaking_only(monkeypatch: pytest.MonkeyPatch) -> None:
    node, _, _ = make_node(monkeypatch)
    try:
        node._on_device_state(StringMsg(data=json.dumps({'state': 'ARRIVED'})))
        assert node._device_state_allows_sign() is True

        node._on_device_state(StringMsg(data=json.dumps({'state': 'SPEAKING'})))
        assert node._device_state_allows_sign() is True

        node._on_device_state(StringMsg(data=json.dumps({'state': 'MOVING'})))
        assert node._device_state_allows_sign() is False

        node._on_device_state(StringMsg(data='not-json'))
        assert node._device_state == 'IDLE'
        assert node._device_state_allows_sign() is False
    finally:
        node.destroy_node()


def test_perception_with_no_targets_publishes_arm_withdrawn(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._on_perception(FakePerceptionTargets([]))
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'NO_RESULT'
        assert payload.reason == 'arm_withdrawn'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_body_kps_array_message_is_parsed_into_candidate(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._annotations = [
            make_region_exhibit('exhibit_002', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]
        node._on_perception(make_body_kps_msg())
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'CANDIDATE'
        assert payload.exhibit_id == 'exhibit_002'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_hand_kps_array_enables_body_plus_finger_source(monkeypatch: pytest.MonkeyPatch) -> None:
    node, _, sign_publisher = make_node(monkeypatch)
    try:
        node._annotations = [
            make_region_exhibit('exhibit_002', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]

        node._on_perception(make_body_and_hand_kps_msg())

        payload = node.last_debug_payload
        assert payload is not None
        assert payload['state'] == 'CANDIDATE'
        assert payload['candidate_source'] == 'body_plus_finger'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_2d_landmarks_without_depth_publish_no_joints(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    marker_publisher = StubMarkerPublisher()
    node._debug_marker_publisher = marker_publisher
    try:
        node._on_perception(make_2d_pointing_msg())
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'NO_RESULT'
        assert payload.reason == 'no_joints'
        raw_payload = node.last_debug_payload
        assert raw_payload is not None
        assert raw_payload['raw_joint_entries'] == 4
        assert raw_payload['depth_joint_entries'] == 0
        assert raw_payload['has_depth_cache'] is False
        assert raw_payload['has_camera_info'] is False
        wire_payload = json.loads(debug_publisher.messages[-1])
        assert wire_payload['raw_joint_entries'] == 4
        assert wire_payload['depth_joint_entries'] == 0
        assert marker_publisher.messages == []
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_non_metric_landmarks_publish_no_joints(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    marker_publisher = StubMarkerPublisher()
    node._debug_marker_publisher = marker_publisher
    try:
        node._on_perception(make_non_metric_pointing_msg())
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'NO_RESULT'
        assert payload.reason == 'no_joints'
        assert marker_publisher.messages == []
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_tf_failure_publishes_debug_only(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch, tf_available=False)
    try:
        node._on_tf_check_timer()
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'TF_FAILURE'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_transient_tf_failure_after_healthy_check_is_debounced(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_buffer = FakeBuffer(available=True)
    monkeypatch.setattr(selector_node_module, 'Buffer', lambda: fake_buffer)
    monkeypatch.setattr(selector_node_module, 'TransformListener', lambda *args, **kwargs: object())
    node = MuseumPointingSelector(
        parameter_overrides=[
            Parameter('tf_recheck_period_sec', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    debug_publisher = StubPublisher()
    sign_publisher = StubPublisher()
    node._debug_publisher = debug_publisher
    node._sign_publisher = sign_publisher
    try:
        fake_buffer.available = False
        node._on_tf_check_timer()
        assert debug_publisher.messages == []

        node._last_tf_available_time_sec -= (
            selector_node_module.DEFAULT_TF_RECENT_AVAILABLE_GRACE_SEC + 1.0
        )
        node._on_tf_check_timer()
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'TF_FAILURE'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_recently_available_tf_suppresses_periodic_tf_failure(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_buffer = FakeBuffer(available=True)
    monkeypatch.setattr(selector_node_module, 'Buffer', lambda: fake_buffer)
    monkeypatch.setattr(selector_node_module, 'TransformListener', lambda *args, **kwargs: object())
    node = MuseumPointingSelector(
        parameter_overrides=[
            Parameter('tf_recheck_period_sec', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    debug_publisher = StubPublisher()
    sign_publisher = StubPublisher()
    node._debug_publisher = debug_publisher
    node._sign_publisher = sign_publisher
    try:
        fake_buffer.available = False
        node._last_tf_available_time_sec = node.get_clock().now().nanoseconds / 1_000_000_000.0
        node._on_tf_check_timer()
        assert debug_publisher.messages == []
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_recent_perception_suppresses_timer_tf_failure(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_buffer = FakeBuffer(available=False)
    monkeypatch.setattr(selector_node_module, 'Buffer', lambda: fake_buffer)
    monkeypatch.setattr(selector_node_module, 'TransformListener', lambda *args, **kwargs: object())
    node = MuseumPointingSelector(
        parameter_overrides=[
            Parameter('tf_recheck_period_sec', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    debug_publisher = StubPublisher()
    sign_publisher = StubPublisher()
    node._debug_publisher = debug_publisher
    node._sign_publisher = sign_publisher
    try:
        node._last_tf_available_time_sec = None
        node._last_perception_time_sec = node.get_clock().now().nanoseconds / 1_000_000_000.0
        node._on_tf_check_timer()
        assert debug_publisher.messages == []
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_lifted_ray_applies_transform_translation(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(
        monkeypatch,
        transform=make_transform(translation=(1.0, 0.0, 0.0)),
    )
    try:
        node._annotations = [
            make_region_exhibit('translated', x_min=2.8, y_min=-0.5, x_max=3.8, y_max=0.5),
        ]
        node._on_perception(make_pointing_msg())
        payload = node.last_debug_payload
        assert payload is not None
        assert payload['state'] == 'CANDIDATE'
        assert payload['exhibit_id'] == 'translated'
        assert payload['ray_origin_3d'][0] == pytest.approx(2.0, abs=1e-9)
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_future_extrapolation_falls_back_to_latest_transform(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_buffer = FakeBuffer(
        available=True,
        transform=make_transform(translation=(1.0, 0.0, 0.0)),
    )
    fake_buffer.raise_future_extrapolation_once = True
    monkeypatch.setattr(selector_node_module, 'Buffer', lambda: fake_buffer)
    monkeypatch.setattr(selector_node_module, 'TransformListener', lambda *args, **kwargs: object())
    node = MuseumPointingSelector(
        parameter_overrides=[
            Parameter('tf_recheck_period_sec', Parameter.Type.DOUBLE, 60.0),
        ]
    )
    debug_publisher = StubPublisher()
    sign_publisher = StubPublisher()
    node._debug_publisher = debug_publisher
    node._sign_publisher = sign_publisher
    try:
        node._annotations = [
            make_region_exhibit('translated', x_min=2.8, y_min=-0.5, x_max=3.8, y_max=0.5),
        ]
        node._on_perception(make_pointing_msg())
        payload = node.last_debug_payload
        assert payload is not None
        assert payload['state'] == 'CANDIDATE'
        assert payload['exhibit_id'] == 'translated'
        assert fake_buffer.lookup_calls == 2
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_no_exhibit_hit_publishes_no_result(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._annotations = [
            make_region_exhibit('far_away', x_min=10.0, y_min=10.0, x_max=11.0, y_max=11.0),
        ]
        node._on_perception(make_pointing_msg())
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'NO_RESULT'
        assert payload.reason == 'no_exhibit_hit'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_no_exhibit_hit_publishes_debug_marker(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    marker_publisher = StubMarkerPublisher()
    node._debug_marker_publisher = marker_publisher
    try:
        node._annotations = [
            make_region_exhibit('far_away', x_min=10.0, y_min=10.0, x_max=11.0, y_max=11.0),
        ]
        node._on_perception(make_pointing_msg())
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'NO_RESULT'
        assert payload.reason == 'no_exhibit_hit'
        assert len(marker_publisher.messages) == 1
        marker_array = marker_publisher.messages[-1]
        namespaces = {marker.ns for marker in marker_array.markers}
        assert namespaces == {
            'pointing_debug_ray',
            'pointing_person_position',
            'pointing_person_label',
        }
        ray_marker = next(marker for marker in marker_array.markers if marker.ns == 'pointing_debug_ray')
        person_marker = next(marker for marker in marker_array.markers if marker.ns == 'pointing_person_position')
        label_marker = next(marker for marker in marker_array.markers if marker.ns == 'pointing_person_label')
        assert len(ray_marker.points) == 2
        assert person_marker.type == person_marker.SPHERE
        assert person_marker.pose.position.x == pytest.approx(ray_marker.points[0].x, abs=1e-9)
        assert person_marker.pose.position.y == pytest.approx(ray_marker.points[0].y, abs=1e-9)
        assert label_marker.text == 'person'
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_arm_withdrawn_does_not_immediately_delete_recent_marker(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    marker_publisher = StubMarkerPublisher()
    node._debug_marker_publisher = marker_publisher
    try:
        node._annotations = [
            make_region_exhibit('far_away', x_min=10.0, y_min=10.0, x_max=11.0, y_max=11.0),
        ]
        node._on_perception(make_pointing_msg())
        first_marker = marker_publisher.messages[-1].markers[0]
        assert first_marker.action == first_marker.ADD

        before_count = len(marker_publisher.messages)
        node._on_perception(FakePerceptionTargets([]))
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.reason == 'arm_withdrawn'
        assert len(marker_publisher.messages) == before_count
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_enable_pointing_false_stays_silent(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch, enable_pointing=False)
    try:
        node._on_perception(make_pointing_msg())
        assert debug_publisher.messages == []
        assert sign_publisher.messages == []
    finally:
        node.destroy_node()


def test_depth_enriched_entries_use_cached_depth_and_intrinsics(monkeypatch: pytest.MonkeyPatch) -> None:
    node, _, _ = make_node(monkeypatch)
    try:
        camera_info = CameraInfo()
        camera_info.k = [100.0, 0.0, 1.0, 0.0, 100.0, 1.0, 0.0, 0.0, 1.0]
        node._on_camera_info(camera_info)

        depth = Image()
        depth.width = 3
        depth.height = 3
        depth.encoding = '32FC1'
        depth.data = struct.pack('<9f', 0.0, 0.0, 0.0, 0.0, 2.0, 2.0, 0.0, 0.0, 0.0)
        node._on_depth_image(depth)

        enriched = node._depth_enriched_entries([
            ('left_hand', (1.0, 1.0, 0.0)),
        ])

        assert enriched['left_hand'] == pytest.approx((0.0, 0.0, 2.0), abs=1e-9)
    finally:
        node.destroy_node()


def test_depth_image_to_grid_supports_16uc1(monkeypatch: pytest.MonkeyPatch) -> None:
    node, _, _ = make_node(monkeypatch)
    try:
        depth = Image()
        depth.width = 2
        depth.height = 1
        depth.encoding = '16UC1'
        depth.data = struct.pack('<2H', 1500, 2500)

        grid = node._depth_image_to_grid(depth)

        assert grid is not None
        assert len(grid) == 1
        assert len(grid[0]) == 2
        assert grid[0][0] == pytest.approx(1.5, abs=1e-9)
        assert grid[0][1] == pytest.approx(2.5, abs=1e-9)
    finally:
        node.destroy_node()


def test_depth_image_to_grid_supports_mono16(monkeypatch: pytest.MonkeyPatch) -> None:
    node, _, _ = make_node(monkeypatch)
    try:
        depth = Image()
        depth.width = 2
        depth.height = 1
        depth.encoding = 'mono16'
        depth.data = struct.pack('<2H', 1200, 3400)

        grid = node._depth_image_to_grid(depth)

        assert grid is not None
        assert len(grid) == 1
        assert len(grid[0]) == 2
        assert grid[0][0] == pytest.approx(1.2, abs=1e-9)
        assert grid[0][1] == pytest.approx(3.4, abs=1e-9)
    finally:
        node.destroy_node()


def test_perception_uses_depth_enrichment_for_2d_landmarks(monkeypatch: pytest.MonkeyPatch) -> None:
    node, debug_publisher, sign_publisher = make_node(monkeypatch)
    try:
        node._device_state = 'ARRIVED'
        node._device_state_valid = True
        node._annotations = [
            make_region_exhibit('depth_hit', x_min=1.8, y_min=-0.5, x_max=2.8, y_max=0.5),
        ]
        clock = FakeClock()
        node._gate = StabilityGate(hold_window_sec=0.1, clock=clock)

        camera_info = CameraInfo()
        camera_info.k = [10.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 1.0]
        node._on_camera_info(camera_info)

        depth = Image()
        depth.width = 11
        depth.height = 1
        depth.encoding = '32FC1'
        values = [1.2] * 11
        depth.data = struct.pack('<11f', *values)
        node._on_depth_image(depth)

        msg = make_2d_pointing_msg()
        node._on_perception(msg)
        assert sign_publisher.messages == []
        first = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert first.state == 'CANDIDATE'
        assert first.exhibit_id == 'depth_hit'

        clock.advance(0.11)
        node._on_perception(msg)
        assert sign_publisher.messages == ['EXHIBIT:depth_hit']
    finally:
        node.destroy_node()


def test_debug_publish_rate_limit_coalesces_stable_states(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_buffer = FakeBuffer(available=True)
    monkeypatch.setattr(selector_node_module, 'Buffer', lambda: fake_buffer)
    monkeypatch.setattr(selector_node_module, 'TransformListener', lambda *args, **kwargs: object())
    node = MuseumPointingSelector(
        parameter_overrides=[
            Parameter('tf_recheck_period_sec', Parameter.Type.DOUBLE, 60.0),
            Parameter('debug_min_publish_interval_sec', Parameter.Type.DOUBLE, 0.5),
        ]
    )
    debug_publisher = StubPublisher()
    node._debug_publisher = debug_publisher
    clock = FakeClock()
    node._now_sec = clock  # type: ignore[method-assign]
    try:
        debug = PointingDebugState.no_result(reason='arm_withdrawn', frame_id='map')
        node._publish_debug_state(debug)
        assert len(debug_publisher.messages) == 1

        node._publish_debug_state(debug)
        assert len(debug_publisher.messages) == 1

        clock.advance(0.6)
        node._publish_debug_state(debug)
        assert len(debug_publisher.messages) == 2

        candidate = PointingDebugState.candidate(
            exhibit_id='exhibit_001',
            confidence=0.9,
            reason='resolved',
            ray_origin_3d=(1.0, 0.0, 1.0),
            ray_direction_3d=(1.0, 0.0, 0.0),
            frame_id='map',
        )
        node._publish_debug_state(candidate)
        assert len(debug_publisher.messages) == 3
        payload = PointingDebugState.from_json(debug_publisher.messages[-1])
        assert payload.state == 'CANDIDATE'
    finally:
        node.destroy_node()
