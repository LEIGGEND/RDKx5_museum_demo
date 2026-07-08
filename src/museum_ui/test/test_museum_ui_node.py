import json
import sys
import threading
from pathlib import Path

from std_msgs.msg import String

_PKG_SRC = Path(__file__).resolve().parents[1]
if str(_PKG_SRC) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC))

from museum_ui.museum_ui_node import ExhibitState, MuseumUINode  # noqa: E402


class StubPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def make_node_stub() -> MuseumUINode:
    node = MuseumUINode.__new__(MuseumUINode)
    node.exhibits = {
        'exhibit_001': ExhibitState('exhibit_001', {'name': '越王勾践剑', 'era': '春秋晚期', 'location': '湖北江陵望山一号楚墓', 'description': 'intro'}),
        'exhibit_002': ExhibitState('exhibit_002', {'name': '三星堆金面铜人像', 'era': '商代晚期', 'location': '四川广汉三星堆遗址二号祭祀坑', 'description': 'intro'}),
    }
    node.exhibit_order = ['exhibit_001', 'exhibit_002']
    node.alias_map = {'exhibit_001': 'exhibit_001', 'exhibit_002': 'exhibit_002'}
    node._current_exhibit = None
    node._lock = threading.Lock()
    node._navigation_summary = '等待导航状态'
    node._tts_busy = False
    node._device_state = MuseumUINode.default_device_state()
    node._device_state_at = ''
    node.start_speaking_pub = StubPublisher()
    node.end_speaking_pub = StubPublisher()
    node.ui_select_exhibit_pub = StubPublisher()
    return node


def test_device_state_updates_api_state_and_current_exhibit() -> None:
    node = make_node_stub()
    node.on_device_state(
        String(
            data=json.dumps(
                {
                    'state': 'ARRIVED',
                    'navigation_phase': 'ARRIVED',
                    'current_exhibit_id': 'exhibit_001',
                    'current_exhibit_name': '越王勾践剑',
                    'can_start_speaking': True,
                    'gesture_enabled': True,
                    'guide_status_text': '已到达越王勾践剑，可开始讲解',
                },
                ensure_ascii=False,
            )
        )
    )

    state = node.get_api_state()

    assert state['exhibit_id'] == 'exhibit_001'
    assert state['device_state'] == 'ARRIVED'
    assert state['can_start_speaking'] is True
    assert state['gesture_enabled'] is True
    assert state['guide_status_text'] == '已到达越王勾践剑，可开始讲解'


def test_arrived_without_start_permission_keeps_card_but_no_popup_flag() -> None:
    node = make_node_stub()
    node.on_device_state(
        String(
            data=json.dumps(
                {
                    'state': 'ARRIVED',
                    'navigation_phase': 'ARRIVED',
                    'current_exhibit_id': 'exhibit_001',
                    'current_exhibit_name': '越王勾践剑',
                    'can_start_speaking': False,
                    'guide_status_text': '已到达越王勾践剑',
                },
                ensure_ascii=False,
            )
        )
    )

    state = node.get_api_state()

    assert state['exhibit_id'] == 'exhibit_001'
    assert state['device_state'] == 'ARRIVED'
    assert state['can_start_speaking'] is False


def test_start_speaking_success_publishes_current_exhibit() -> None:
    node = make_node_stub()
    node._device_state = {
        **MuseumUINode.default_device_state(),
        'state': 'ARRIVED',
        'current_exhibit_id': 'exhibit_001',
        'can_start_speaking': True,
    }

    status, payload = node.handle_start_speaking_request(b'{"target":"current_exhibit"}')

    assert int(status) == 200
    assert payload['ok'] is True
    assert payload['state'] == 'SPEAKING'
    assert [msg.data for msg in node.start_speaking_pub.messages] == ['current_exhibit']
    assert node._device_state['state'] == 'ARRIVED'


def test_device_state_with_empty_exhibit_clears_current_card() -> None:
    node = make_node_stub()
    node._current_exhibit = node.exhibits['exhibit_001']

    node.on_device_state(
        String(
            data=json.dumps(
                {
                    'state': 'IDLE',
                    'navigation_phase': 'IDLE',
                    'current_exhibit_id': None,
                    'can_start_speaking': False,
                    'guide_status_text': '等待导览',
                },
                ensure_ascii=False,
            )
        )
    )

    assert node.current_exhibit is None


def test_start_speaking_rejects_when_not_arrived() -> None:
    node = make_node_stub()
    node._device_state = {
        **MuseumUINode.default_device_state(),
        'state': 'MOVING',
        'current_exhibit_id': 'exhibit_001',
        'can_start_speaking': False,
    }

    status, payload = node.handle_start_speaking_request(b'{"target":"current_exhibit"}')

    assert int(status) == 409
    assert payload['ok'] is False
    assert payload['state'] == 'MOVING'
    assert node.start_speaking_pub.messages == []


def test_moving_device_state_does_not_expose_exhibit_card() -> None:
    node = make_node_stub()
    node.on_device_state(
        String(
            data=json.dumps(
                {
                    'state': 'MOVING',
                    'navigation_phase': 'MOVING',
                    'current_exhibit_id': 'exhibit_001',
                    'current_exhibit_name': '越王勾践剑',
                    'can_start_speaking': False,
                    'guide_status_text': '前往越王勾践剑中',
                },
                ensure_ascii=False,
            )
        )
    )

    state = node.get_api_state()

    assert state['device_state'] == 'MOVING'
    assert state['current_exhibit_id'] == 'exhibit_001'
    assert state['exhibit_id'] is None
    assert node.current_exhibit is None


def test_start_speaking_rejects_malformed_payload() -> None:
    node = make_node_stub()

    status, payload = node.handle_start_speaking_request(b'{"target":"other"}')

    assert int(status) == 400
    assert payload['ok'] is False
    assert node.start_speaking_pub.messages == []


def test_end_speaking_accepts_arrived_or_speaking() -> None:
    node = make_node_stub()
    node.end_speaking_pub = StubPublisher()
    node._device_state = {
        **MuseumUINode.default_device_state(),
        'state': 'SPEAKING',
        'current_exhibit_id': 'exhibit_001',
    }

    status, payload = node.handle_end_speaking_request(b'{"target":"current_exhibit"}')

    assert int(status) == 200
    assert payload['ok'] is True
    assert [msg.data for msg in node.end_speaking_pub.messages] == ['current_exhibit']


def test_end_speaking_decline_returns_idle_state() -> None:
    node = make_node_stub()
    node.end_speaking_pub = StubPublisher()
    node._device_state = {
        **MuseumUINode.default_device_state(),
        'state': 'ARRIVED',
        'current_exhibit_id': 'exhibit_001',
        'can_start_speaking': True,
    }

    status, payload = node.handle_end_speaking_request(b'{"target":"current_exhibit","reason":"decline"}')

    assert int(status) == 200
    assert payload['ok'] is True
    assert payload['state'] == 'IDLE'
    assert [msg.data for msg in node.end_speaking_pub.messages] == ['decline_current_exhibit']


def test_end_speaking_rejects_idle() -> None:
    node = make_node_stub()
    node.end_speaking_pub = StubPublisher()

    status, payload = node.handle_end_speaking_request(b'{"target":"current_exhibit"}')

    assert int(status) == 409
    assert payload['ok'] is False
    assert node.end_speaking_pub.messages == []


def test_api_state_exposes_catalog_order() -> None:
    node = make_node_stub()

    state = node.get_api_state()

    assert [item['exhibit_id'] for item in state['catalog']] == ['exhibit_001', 'exhibit_002']
    assert state['catalog'][0]['name'] == '越王勾践剑'
    assert state['catalog'][1]['location'] == '四川广汉三星堆遗址二号祭祀坑'


def test_select_exhibit_publishes_navigation_request() -> None:
    node = make_node_stub()

    status, payload = node.handle_select_exhibit_request(b'{"exhibit_id":"exhibit_002"}')

    assert int(status) == 200
    assert payload['ok'] is True
    assert payload['state'] == 'MOVING'
    assert '三星堆金面铜人像' in payload['message']
    assert [msg.data for msg in node.ui_select_exhibit_pub.messages] == ['exhibit_002']


def test_select_exhibit_rejects_unknown_exhibit() -> None:
    node = make_node_stub()

    status, payload = node.handle_select_exhibit_request(b'{"exhibit_id":"missing"}')

    assert int(status) == 404
    assert payload['ok'] is False
    assert node.ui_select_exhibit_pub.messages == []
