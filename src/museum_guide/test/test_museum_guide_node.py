import json
import time

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from museum_guide.museum_guide_node import MuseumGuide


class StubPublisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def build_guide_node(monkeypatch, extra_parameters=None) -> MuseumGuide:
    parameter_overrides = [
        Parameter('navigation_request_topic', value='/museum_navigation/go_to_exhibit'),
        Parameter('navigation_status_topic', value='/museum_navigation/status'),
        Parameter('arrival_event_topic', value='/museum_navigation/arrival_event'),
        Parameter('api_key', value=''),
        Parameter('base_url', value='https://dashscope.aliyuncs.com/compatible-mode/v1'),
        Parameter('model', value='qwen3.6-flash'),
        Parameter('prerecorded_enabled', value=False),
        Parameter('wake_active_window_sec', value=8.0),
        Parameter('dialog_active_window_sec', value=20.0),
        Parameter('guide_confirmation_timeout_sec', value=20.0),
        Parameter('exhibit_ids', value=['exhibit_001', 'exhibit_002', 'exhibit_003']),
        Parameter('exhibit_names', value=['越王勾践剑', '三星堆金面铜人像', '后母戊鼎']),
        Parameter(
            'exhibit_files',
            value=['exhibits/yuewang_goujian_sword.md', 'exhibits/sanxingdui_golden_head.md', 'exhibits/houmuwu_ding.md'],
        ),
        Parameter(
            'exhibit_aliases',
            value=[
                'exhibit_001|yuewang_goujian_sword',
                'exhibit_002|sanxingdui_golden_head|三星堆金面铜人像|三星堆金面铜人头像',
                'exhibit_003|houmuwu_ding|后母戊鼎|司母戊鼎',
            ],
        ),
        Parameter('fallback_intros', value=['a', 'b', 'c']),
    ]
    if extra_parameters:
        parameter_overrides.extend(extra_parameters)
    node = MuseumGuide(parameter_overrides=parameter_overrides)
    node.navigation_request_pub = StubPublisher()
    node.device_state_pub = StubPublisher()
    node.tts_busy_pub = StubPublisher()
    node.tts_control_pub = StubPublisher()
    spoken = []
    gateway_requests = []
    monkeypatch.setattr(node, 'speak', lambda text: spoken.append(text))

    def fake_run_gateway_request(prompt: str, fallback_prefix: str, fallback_intro: str, **kwargs) -> None:
        gateway_requests.append({
            'prompt': prompt,
            'fallback_prefix': fallback_prefix,
            'fallback_intro': fallback_intro,
            **kwargs,
        })

    monkeypatch.setattr(node, 'run_gateway_request', fake_run_gateway_request)
    node._test_spoken = spoken
    node._test_gateway_requests = gateway_requests
    return node


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture()
def guide_node(monkeypatch) -> MuseumGuide:
    node = build_guide_node(monkeypatch)
    yield node
    node.destroy_node()


def test_idle_wake_only_acknowledges_and_defers_inline_navigation_asr(guide_node: MuseumGuide) -> None:
    guide_node.on_asr(String(data='你好地瓜带我去后母戊鼎'))

    assert guide_node.navigation_request_pub.messages == []
    assert len(guide_node._test_spoken) == 1


def test_idle_wake_window_accepts_navigation_asr(guide_node: MuseumGuide) -> None:
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='带我去后母戊鼎'))

    assert [msg.data for msg in guide_node.navigation_request_pub.messages] == ['exhibit_003']
    assert guide_node._test_spoken == ['好的，我带您去后母戊鼎。请跟我来。']


def test_idle_navigation_intent_unknown_destination_replies_without_navigating(guide_node: MuseumGuide) -> None:
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='带我去洗手间'))

    assert guide_node.navigation_request_pub.messages == []
    assert guide_node._test_spoken == [guide_node.navigation_unknown_text]


def test_idle_navigation_confirmation_flow_is_allowed(guide_node: MuseumGuide) -> None:
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='带我去后母五顶'))
    guide_node.on_asr(String(data='是'))

    assert [msg.data for msg in guide_node.navigation_request_pub.messages] == ['exhibit_003']
    assert guide_node._test_spoken[0] == '您是想去后母戊鼎吗？'
    assert guide_node._test_spoken[1] == '好的，我带您去后母戊鼎。请跟我来。'


def test_ui_select_exhibit_reuses_navigation_accept_reply(guide_node: MuseumGuide) -> None:
    guide_node.on_ui_select_exhibit(String(data='exhibit_002'))

    assert [msg.data for msg in guide_node.navigation_request_pub.messages] == ['exhibit_002']
    assert guide_node._test_spoken == ['好的，我带您去三星堆金面铜人像。请跟我来。']
    assert guide_node.navigation_target_exhibit_id == 'exhibit_002'
    assert guide_node.current_device_state()['state'] == 'MOVING'


def test_idle_navigation_direct_reply_resolves_pending_confirmation(guide_node: MuseumGuide) -> None:
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='带我去后母五顶'))
    guide_node.on_asr(String(data='司母戊鼎'))

    assert [msg.data for msg in guide_node.navigation_request_pub.messages] == ['exhibit_003']
    assert guide_node._test_spoken[0] == '您是想去后母戊鼎吗？'
    assert guide_node._test_spoken[1] == '好的，我带您去后母戊鼎。请跟我来。'


def test_arrival_event_prompts_for_intro_confirmation(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_003'})))

    assert guide_node.current_exhibit_id == 'exhibit_003'
    assert guide_node._test_spoken[-1] == '已经到达后母戊鼎，是否需要我给您讲一讲有关这个展品的介绍？'
    state = guide_node.current_device_state()
    assert state['state'] == 'ARRIVED'
    assert state['navigation_phase'] == 'ARRIVED'
    assert state['current_exhibit_id'] == 'exhibit_003'
    assert state['can_start_speaking'] is True
    assert state['gesture_enabled'] is True
    assert state['pending_guide_confirmation'] is None


def test_arrival_guide_confirmation_yes_runs_intro_request(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_003'})))
    guide_node.on_start_speaking(String(data='current_exhibit'))

    assert guide_node.current_device_state()['state'] == 'SPEAKING'
    assert guide_node.current_device_state()['guide_session_active'] is True
    assert guide_node._test_spoken[-1] == '好的，我来为您介绍。'
    assert guide_node._test_gateway_requests[-1]['prompt_kind'] == 'intro'
    assert guide_node._test_gateway_requests[-1]['context_exhibit_id'] == 'exhibit_003'


def test_demo_mode_arrival_event_auto_starts_intro(monkeypatch) -> None:
    node = build_guide_node(
        monkeypatch,
        extra_parameters=[
            Parameter('auto_start_intro_on_arrival', value=True),
            Parameter('expire_guide_session_on_dialog_timeout', value=False),
        ],
    )
    try:
        node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_003'})))

        state = node.current_device_state()
        assert state['state'] == 'SPEAKING'
        assert state['guide_session_active'] is True
        assert state['can_start_speaking'] is False
        assert node._test_gateway_requests[-1]['prompt_kind'] == 'intro'
        assert node._test_gateway_requests[-1]['context_exhibit_id'] == 'exhibit_003'
        assert node._test_spoken == []
    finally:
        node.destroy_node()


def test_arrival_decline_returns_to_idle_and_marks_exhibit_completed(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_003'})))

    guide_node.on_end_speaking(String(data='decline_current_exhibit'))

    state = guide_node.current_device_state()
    assert state['state'] == 'IDLE'
    assert state['current_exhibit_id'] is None
    assert state['can_start_speaking'] is False
    assert guide_node.arrival_interaction_declined_exhibit_id == 'exhibit_003'
    assert guide_node._test_spoken[-1] == guide_node.arrival_guide_decline_text


def test_start_speaking_accepts_arrived_current_exhibit(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_002'})))

    guide_node.on_start_speaking(String(data='current_exhibit'))

    state = guide_node.current_device_state()
    assert state['state'] == 'SPEAKING'
    assert state['can_start_speaking'] is False
    assert state['guide_session_active'] is True
    assert guide_node._test_gateway_requests[-1]['prompt_kind'] == 'intro'
    assert guide_node._test_gateway_requests[-1]['context_exhibit_id'] == 'exhibit_002'


def test_silent_on_speaking_entry_skips_intro_audio_and_gateway(monkeypatch) -> None:
    node = build_guide_node(
        monkeypatch,
        extra_parameters=[
            Parameter('silent_on_speaking_entry', value=True),
        ],
    )
    try:
        node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_002'})))
        spoken_before = list(node._test_spoken)
        node.on_start_speaking(String(data='current_exhibit'))

        state = node.current_device_state()
        assert state['state'] == 'SPEAKING'
        assert state['guide_session_active'] is True
        assert node._test_spoken == spoken_before
        assert node._test_gateway_requests == []
    finally:
        node.destroy_node()


def test_start_speaking_is_idempotent_while_speaking(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_002'})))
    guide_node.on_start_speaking(String(data='current_exhibit'))
    request_count = len(guide_node._test_gateway_requests)

    guide_node.on_start_speaking(String(data='current_exhibit'))

    assert guide_node.current_device_state()['state'] == 'SPEAKING'
    assert len(guide_node._test_gateway_requests) == request_count


def test_start_speaking_rejects_while_moving(guide_node: MuseumGuide) -> None:
    guide_node.on_navigation_status(
        String(
            data=json.dumps(
                {
                    'phase': 'MOVING',
                    'mode': 'GUIDANCE',
                    'active_exhibit_id': 'exhibit_002',
                },
                ensure_ascii=False,
            )
        )
    )

    guide_node.on_start_speaking(String(data='current_exhibit'))

    state = guide_node.current_device_state()
    assert state['state'] == 'MOVING'
    assert state['can_start_speaking'] is False
    assert 'rejected while device_state=MOVING' in str(state['reason'])
    assert guide_node._test_gateway_requests == []


def test_device_state_maps_failed_navigation_to_idle_with_reason(guide_node: MuseumGuide) -> None:
    guide_node.on_navigation_status(
        String(
            data=json.dumps(
                {
                    'phase': 'FAILED',
                    'mode': 'GUIDANCE',
                    'active_exhibit_id': 'exhibit_002',
                    'failure_reason': 'mock navigation failure',
                },
                ensure_ascii=False,
            )
        )
    )

    state = guide_node.current_device_state()
    assert state['state'] == 'IDLE'
    assert state['navigation_phase'] == 'FAILED'
    assert state['reason'] == 'mock navigation failure'
    assert state['gesture_enabled'] is False


def test_idle_requires_wake_before_asr_question(guide_node: MuseumGuide) -> None:
    guide_node.on_asr(String(data='它是什么年代的'))

    assert guide_node._test_spoken == []
    assert guide_node._test_gateway_requests == []


def test_idle_capability_query_after_wake_is_allowed(guide_node: MuseumGuide) -> None:
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='你能做什么'))

    assert guide_node._test_spoken == [guide_node.capability_response_text]


def test_idle_wake_interrupts_current_tts_busy_playback(guide_node: MuseumGuide) -> None:
    guide_node.tts_busy = True
    guide_node.tts_busy_until = time.monotonic() + 5.0
    guide_node.ignore_asr_until = time.monotonic() + 5.0

    guide_node.on_asr(String(data='你好地瓜'))

    assert guide_node._test_spoken == ['我在。']
    assert guide_node.tts_control_pub.messages[-1].data == 'stop'
    assert guide_node.tts_busy is False


def test_pointing_sign_only_sets_candidate_without_autoplay(guide_node: MuseumGuide) -> None:
    guide_node.on_sign(String(data='EXHIBIT:exhibit_003'))

    assert guide_node.current_pointed_exhibit_id() == 'exhibit_003'
    assert guide_node._test_spoken == []
    assert guide_node._test_gateway_requests == []


def test_pointing_selection_candidate_sets_candidate_without_autoplay(guide_node: MuseumGuide) -> None:
    guide_node.on_pointing_selection(
        String(
            data=json.dumps(
                {
                    'state': 'CANDIDATE',
                    'selected_exhibit_id': 'exhibit_002',
                    'confidence': 0.82,
                    'margin': 0.12,
                    'source': 'body_only',
                    'candidates': [
                        {'exhibit_id': 'exhibit_002'},
                        {'exhibit_id': 'exhibit_003'},
                    ],
                },
                ensure_ascii=False,
            )
        )
    )

    assert guide_node.current_pointed_exhibit_id() == 'exhibit_002'
    assert guide_node.latest_pointing_state == 'CANDIDATE'
    assert guide_node.latest_pointing_candidates == ['exhibit_002', 'exhibit_003']
    assert guide_node._test_spoken == []
    assert guide_node._test_gateway_requests == []


def test_pointing_selection_ambiguous_clears_candidate(guide_node: MuseumGuide) -> None:
    guide_node.on_sign(String(data='EXHIBIT:exhibit_003'))

    guide_node.on_pointing_selection(
        String(
            data=json.dumps(
                {
                    'state': 'AMBIGUOUS',
                    'selected_exhibit_id': 'exhibit_003',
                    'confidence': 0.79,
                    'margin': 0.02,
                    'source': 'body_plus_finger',
                    'candidates': [
                        {'exhibit_id': 'exhibit_003'},
                        {'exhibit_id': 'exhibit_001'},
                    ],
                },
                ensure_ascii=False,
            )
        )
    )

    assert guide_node.current_pointed_exhibit_id() is None
    assert guide_node.latest_pointing_state == 'AMBIGUOUS'


def test_pointing_selection_low_confidence_does_not_set_candidate(guide_node: MuseumGuide) -> None:
    guide_node.on_pointing_selection(
        String(
            data=json.dumps(
                {
                    'state': 'CANDIDATE',
                    'selected_exhibit_id': 'exhibit_001',
                    'confidence': 0.30,
                    'margin': 0.20,
                    'source': 'body_only',
                    'candidates': [
                        {'exhibit_id': 'exhibit_001'},
                    ],
                },
                ensure_ascii=False,
            )
        )
    )

    assert guide_node.current_pointed_exhibit_id() is None
    assert guide_node.latest_pointing_state == 'CANDIDATE'


def test_pointing_followup_intro_request_starts_speaking_without_wake(guide_node: MuseumGuide) -> None:
    guide_node.on_sign(String(data='EXHIBIT:exhibit_003'))

    guide_node.on_asr(String(data='给我讲解一下这个展品'))

    state = guide_node.current_device_state()
    assert state['state'] == 'SPEAKING'
    assert guide_node.current_context_exhibit_id() == 'exhibit_003'
    assert guide_node.current_pointed_exhibit_id() is None
    assert guide_node._test_spoken[-1] == '好的，我来为您介绍。'
    assert guide_node._test_gateway_requests[-1]['prompt_kind'] == 'intro'
    assert guide_node._test_gateway_requests[-1]['context_exhibit_id'] == 'exhibit_003'


def test_pointing_followup_relevant_question_starts_intro_for_pointed_exhibit(guide_node: MuseumGuide) -> None:
    guide_node.on_sign(String(data='EXHIBIT:exhibit_003'))

    guide_node.on_asr(String(data='这个青铜器是什么'))

    state = guide_node.current_device_state()
    assert state['state'] == 'SPEAKING'
    assert guide_node.current_context_exhibit_id() == 'exhibit_003'
    assert guide_node._test_gateway_requests[-1]['prompt_kind'] == 'intro'
    assert guide_node._test_gateway_requests[-1]['context_exhibit_id'] == 'exhibit_003'


def test_moving_rejects_all_asr_even_after_wake_window(guide_node: MuseumGuide) -> None:
    guide_node.on_navigation_status(
        String(
            data=json.dumps(
                {
                    'phase': 'MOVING',
                    'mode': 'GUIDANCE',
                    'active_exhibit_id': 'exhibit_002',
                },
                ensure_ascii=False,
            )
        )
    )
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='带我去后母戊鼎'))

    assert guide_node.navigation_request_pub.messages == []
    assert guide_node._test_gateway_requests == []


def test_end_speaking_clears_arrived_context_to_idle(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_001'})))

    guide_node.on_end_speaking(String(data='current_exhibit'))

    state = guide_node.current_device_state()
    assert state['state'] == 'IDLE'
    assert state['current_exhibit_id'] is None
    assert guide_node.arrival_interaction_declined_exhibit_id == 'exhibit_001'


def test_completed_guide_session_does_not_reenable_arrived_popup(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_001'})))
    guide_node.on_start_speaking(String(data='current_exhibit'))
    guide_node.on_end_speaking(String(data='current_exhibit'))
    guide_node.latest_navigation_phase = 'ARRIVED'
    guide_node.current_exhibit_id = 'exhibit_001'

    state = guide_node.current_device_state()

    assert state['state'] == 'ARRIVED'
    assert state['can_start_speaking'] is False


def test_repeated_arrival_event_for_completed_exhibit_does_not_reprompt(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_001'})))
    first_spoken = list(guide_node._test_spoken)
    guide_node.on_start_speaking(String(data='current_exhibit'))
    guide_node.on_end_speaking(String(data='current_exhibit'))

    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_001'})))

    assert guide_node._test_spoken == first_spoken + ['好的，我来为您介绍。']
    assert guide_node.last_prompt_kind == 'guide_choice_suppressed'


def test_idle_direct_window_with_context_allows_asr_question_processing(guide_node: MuseumGuide) -> None:
    guide_node.set_current_exhibit_context('exhibit_001', source='test')
    guide_node.open_dialog_window('exhibit_001', 20.0)
    guide_node.on_asr(String(data='它是什么年代的'))

    assert len(guide_node._test_gateway_requests) == 1
    assert guide_node._test_gateway_requests[0]['prompt_kind'] == 'qa'


def test_speaking_allows_asr_question_processing(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_001'})))
    guide_node.on_asr(String(data='它是什么年代的'))
    assert guide_node._test_gateway_requests == []

    guide_node.on_start_speaking(String(data='current_exhibit'))
    guide_node.open_dialog_window('exhibit_001', 20.0)
    guide_node.on_asr(String(data='它是什么年代的'))

    assert len(guide_node._test_gateway_requests) == 2
    assert guide_node._test_gateway_requests[-1]['prompt_kind'] == 'qa'


def test_demo_mode_speaking_accepts_followup_without_dialog_window(monkeypatch) -> None:
    node = build_guide_node(
        monkeypatch,
        extra_parameters=[
            Parameter('expire_guide_session_on_dialog_timeout', value=False),
        ],
    )
    try:
        node.set_current_exhibit_context('exhibit_001', source='test')
        node.start_guide_session('exhibit_001', source='test')
        node.guide_session_dialog_window_opened = True
        node.dialog_active_until = time.monotonic() - 1.0

        node.on_asr(String(data='为什么它能千年不锈'))

        state = node.current_device_state()
        assert state['state'] == 'SPEAKING'
        assert node._test_gateway_requests[-1]['prompt_kind'] == 'qa'
    finally:
        node.destroy_node()


def test_speaking_allows_asr_while_request_running_and_interrupts_output(guide_node: MuseumGuide) -> None:
    guide_node.set_current_exhibit_context('exhibit_001', source='test')
    guide_node.start_guide_session('exhibit_001', source='test')
    guide_node.open_dialog_window('exhibit_001', 20.0)
    guide_node.request_running = True
    guide_node.tts_busy = True
    guide_node.tts_busy_until = time.monotonic() + 5.0

    guide_node.on_asr(String(data='它是什么年代的'))

    assert guide_node._test_gateway_requests[-1]['prompt_kind'] == 'qa'
    assert guide_node.tts_control_pub.messages[-1].data == 'stop'
    assert guide_node.request_running is False


def test_speaking_wake_interrupts_current_output_even_while_request_running(guide_node: MuseumGuide) -> None:
    guide_node.set_current_exhibit_context('exhibit_001', source='test')
    guide_node.start_guide_session('exhibit_001', source='test')
    guide_node.request_running = True
    guide_node.tts_busy = True
    guide_node.tts_busy_until = time.monotonic() + 5.0

    guide_node.on_asr(String(data='你好地瓜'))

    assert guide_node._test_spoken == ['我在。']
    assert guide_node.tts_control_pub.messages[-1].data == 'stop'
    assert guide_node.request_running is False


def test_irrelevant_ambient_speech_is_filtered_during_speaking(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_001'})))
    guide_node.on_start_speaking(String(data='current_exhibit'))
    guide_node.open_dialog_window('exhibit_001', 20.0)

    guide_node.on_asr(String(data='今天晚上吃什么'))

    assert [request['prompt_kind'] for request in guide_node._test_gateway_requests] == ['intro']


def test_arrival_guide_confirmation_no_longer_accepts_voice_decline(guide_node: MuseumGuide) -> None:
    guide_node.on_arrival_event(String(data=json.dumps({'exhibit_id': 'exhibit_003'})))
    guide_node.on_asr(String(data='先不用'))

    assert guide_node.pending_guide_confirmation is None
    assert guide_node.current_context_exhibit_id() == 'exhibit_003'
    assert guide_node.current_device_state()['state'] == 'ARRIVED'
    assert guide_node._test_spoken[-1] == '已经到达后母戊鼎，是否需要我给您讲一讲有关这个展品的介绍？'


def test_navigation_status_sets_route_context_but_moving_blocks_asr(guide_node: MuseumGuide) -> None:
    guide_node.on_navigation_status(
        String(
            data=json.dumps(
                {
                    'phase': 'MOVING',
                    'mode': 'GUIDANCE',
                    'active_exhibit_id': 'exhibit_002',
                },
                ensure_ascii=False,
            )
        )
    )
    guide_node.enter_wake_window()
    guide_node.on_asr(String(data='它是什么年代的'))

    assert guide_node.current_context_exhibit_id() == 'exhibit_002'
    assert guide_node._test_gateway_requests == []


def test_idle_dialog_window_rewake_acknowledges_without_clearing_context(guide_node: MuseumGuide) -> None:
    guide_node.set_current_exhibit_context('exhibit_001', source='test')
    guide_node.open_dialog_window('exhibit_001', 20.0)
    guide_node.append_dialog_turn('assistant', '这是一件青铜剑。')

    guide_node.on_asr(String(data='你好地瓜'))

    assert guide_node.current_context_exhibit_id() == 'exhibit_001'
    assert len(guide_node._test_spoken) == 1
    assert len(guide_node.dialog_turn_history) == 1


def test_idle_wake_schedules_followup_window_after_ack(monkeypatch, guide_node: MuseumGuide) -> None:
    monotonic_now = {'value': 100.0}

    def fake_monotonic():
        return monotonic_now['value']

    monkeypatch.setattr('museum_guide.museum_guide_node.time.monotonic', fake_monotonic)
    monkeypatch.setattr('museum_guide.museum_guide_node.time.sleep', lambda _seconds: None)

    guide_node.on_asr(String(data='你好地瓜'))

    assert guide_node.pending_post_tts_window_sec == pytest.approx(guide_node.wake_active_window_sec)


def test_benchmark_request_passes_trace_and_streaming_override(guide_node: MuseumGuide) -> None:
    guide_node.latency_trace_pub = StubPublisher()

    guide_node.on_benchmark_request(
        String(
            data=json.dumps(
                {
                    'trace_id': 'trace-123',
                    'question': '它是什么年代的',
                    'exhibit_id': 'exhibit_002',
                    'streaming_enabled': True,
                },
                ensure_ascii=False,
            )
        )
    )

    assert guide_node.current_context_exhibit_id() == 'exhibit_002'
    assert len(guide_node._test_gateway_requests) == 1
    assert guide_node._test_gateway_requests[-1]['trace_id'] == 'trace-123'
    assert guide_node._test_gateway_requests[-1]['streaming_enabled'] is True
    trace_events = [json.loads(msg.data)['event'] for msg in guide_node.latency_trace_pub.messages]
    assert trace_events[:2] == ['command_received', 'command_accepted']
    assert 'prompt_ready' in trace_events


def test_split_completed_stream_segments_keeps_unfinished_tail(guide_node: MuseumGuide) -> None:
    segments, remainder = guide_node.split_completed_stream_segments('第一句。第二句还没说完')

    assert segments == []
    assert remainder == '第一句。第二句还没说完'


def test_split_completed_stream_segments_waits_for_longer_natural_chunk(guide_node: MuseumGuide) -> None:
    segments, remainder = guide_node.split_completed_stream_segments(
        '第一句比较完整，适合先播报出来，而且长度已经足够自然，也不会只剩几个字就急着断开。第二句还没说完'
    )

    assert segments == ['第一句比较完整，适合先播报出来，而且长度已经足够自然，也不会只剩几个字就急着断开。']
    assert remainder == '第二句还没说完'


def test_normalize_tts_text_converts_numbers_and_units() -> None:
    normalized = MuseumGuide.normalize_tts_text('1965年出土，通长55.7 cm，重832.84 kg。')

    assert normalized == '一九六五年出土，通长五十五点七厘米，重八百三十二点八四千克。'


def test_prompt_contains_asr_alias_and_chinese_number_rules(guide_node: MuseumGuide) -> None:
    exhibit = guide_node.exhibits['exhibit_003']

    prompt = guide_node.build_intro_prompt(exhibit)

    assert '所有数字必须写成中文汉字读法' in prompt
    assert '常见别名和误识别' in prompt
    assert '后母戊鼎' in prompt
