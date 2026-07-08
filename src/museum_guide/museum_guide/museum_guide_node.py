import os
import json
import re
import threading
import time
import uuid
from collections import deque
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Set

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Bool, String

from museum_guide.voice_intents import (
    DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE,
    contains_pattern,
    match_navigation_request,
    normalize_text,
    resolve_destination_candidate_text,
    resolve_navigation_destination,
    split_wake_prefix,
)
from museum_guide.asset_catalog import PreRecordedCatalog, PreRecordedResponse, load_catalog

try:
    from openai import OpenAI
except ImportError:
    OpenAI = None


@dataclass(frozen=True)
class Exhibit:
    exhibit_id: str
    name: str
    context: str
    aliases: Set[str]
    fallback_intro: str


class MuseumGuide(Node):
    def __init__(self, **kwargs):
        super().__init__('museum_guide', **kwargs)

        self.declare_parameter('asr_topic', '/asr_text')
        self.declare_parameter('tts_topic', '/tts_text')
        self.declare_parameter('tts_busy_topic', '/museum_guide/tts_busy')
        self.declare_parameter('tts_control_topic', '/matcha_tts/control')
        self.declare_parameter('dialog_state_topic', '/museum_guide/dialog_state')
        self.declare_parameter('dialog_active_topic', '/museum_guide/dialog_active')
        self.declare_parameter('device_state_topic', '/museum_guide/device_state')
        self.declare_parameter('start_speaking_topic', '/museum_guide/start_speaking')
        self.declare_parameter('end_speaking_topic', '/museum_guide/end_speaking')
        self.declare_parameter('ui_select_exhibit_topic', '/museum_guide/ui_select_exhibit')
        self.declare_parameter('device_state_publish_period_sec', 1.0)
        self.declare_parameter('benchmark_request_topic', '/museum_guide/benchmark_request')
        self.declare_parameter('latency_trace_topic', '/museum_guide/latency_trace')
        self.declare_parameter('tts_trace_topic', '/museum_guide/tts_trace')
        self.declare_parameter('prerecorded_request_topic', '/museum_guide/prerecorded_playback')
        self.declare_parameter('prerecorded_enabled', True)
        self.declare_parameter('prerecorded_fallback_to_tts', True)
        self.declare_parameter('prerecorded_catalog_file', 'config/prerecorded_responses.yaml')
        self.declare_parameter('navigation_request_topic', '/museum_navigation/go_to_exhibit')
        self.declare_parameter('navigation_status_topic', '/museum_navigation/status')
        self.declare_parameter('arrival_event_topic', '/museum_navigation/arrival_event')
        self.declare_parameter('sign_topic', '/sign')
        self.declare_parameter('pointing_selection_topic', '/museum_pointing/selection')
        self.declare_parameter('api_key', '')
        self.declare_parameter('api_key_env', 'DASHSCOPE_API_KEY')
        self.declare_parameter('base_url', 'https://dashscope.aliyuncs.com/compatible-mode/v1')
        self.declare_parameter('model', 'qwen-plus')
        self.declare_parameter('request_timeout_sec', 20.0)
        self.declare_parameter('enable_streaming_response', False)
        self.declare_parameter('enable_thinking', False)
        self.declare_parameter('max_response_chars', 260)
        self.declare_parameter('max_tts_segment_chars', 90)
        self.declare_parameter('min_streaming_segment_chars', 32)
        self.declare_parameter('tts_chars_per_second', 4.5)
        self.declare_parameter('tts_segment_pause_sec', 0.8)
        self.declare_parameter('asr_resume_margin_sec', 1.5)
        self.declare_parameter('wake_active_window_sec', 6.0)
        self.declare_parameter('dialog_active_window_sec', 20.0)
        self.declare_parameter('auto_start_intro_on_arrival', False)
        self.declare_parameter('expire_guide_session_on_dialog_timeout', True)
        self.declare_parameter('silent_on_speaking_entry', False)
        self.declare_parameter('temperature', 0.4)
        self.declare_parameter('dialog_history_turn_limit', 4)
        self.declare_parameter('exhibit_id', 'exhibit_001')
        self.declare_parameter('exhibit_name', '越王勾践剑')
        self.declare_parameter('exhibit_file', 'exhibits/yuewang_goujian_sword.md')
        self.declare_parameter('exhibit_aliases_legacy', ['exhibit_001', 'yuewang_goujian_sword'])
        self.declare_parameter('exhibit_ids', ['exhibit_001'])
        self.declare_parameter('exhibit_names', ['越王勾践剑'])
        self.declare_parameter('exhibit_files', ['exhibits/yuewang_goujian_sword.md'])
        self.declare_parameter('exhibit_aliases', ['exhibit_001|yuewang_goujian_sword'])
        self.declare_parameter(
            'fallback_intros',
            ['越王勾践剑是春秋晚期青铜剑，1965年出土于湖北江陵望山楚墓。'],
        )
        self.declare_parameter('no_exhibit_text', '我还没有当前展品上下文，请先选择展品或等待到达展品。')
        self.declare_parameter('no_exhibit_followup_text', '我还没有当前展品上下文，请先选择展品或等待到达展品后再追问。')
        self.declare_parameter('api_key_missing_text', '大模型网关的 API Key 还没有配置。我先为您播报本地展品简介。')
        self.declare_parameter('gateway_error_text', '云端讲解暂时不可用。我先为您介绍这件展品的基本信息。')
        self.declare_parameter('fallback_intro', '越王勾践剑是春秋晚期青铜剑，1965年出土于湖北江陵望山楚墓。')
        self.declare_parameter('wake_keywords', ['地瓜地瓜', '你好地瓜', '地瓜', '瓜', '你好'])
        self.declare_parameter('wake_ack_texts', ['我在。', '想让我做什么？', '诶，我在听。'])
        self.declare_parameter(
            'qa_relevance_reference_patterns',
            ['它', '这个', '这件', '这把', '这尊', '这座', '这幅', '这个展品', '这个文物', '这个藏品'],
        )
        self.declare_parameter(
            'qa_relevance_intent_patterns',
            ['为什么', '怎么', '如何', '多少', '哪里', '哪个', '哪一', '谁', '什么', '吗', '呢', '介绍', '讲讲', '说说', '我想知道', '告诉我'],
        )
        self.declare_parameter(
            'qa_relevance_standalone_patterns',
            ['再讲一遍', '再介绍一下', '详细说说', '详细讲讲', '继续讲', '展开讲', '再说说'],
        )
        self.declare_parameter(
            'capability_patterns',
            ['你能做什么', '你会做什么', '有什么功能', '介绍一下你的功能'],
        )
        self.declare_parameter(
            'capability_response_text',
            '我可以讲解当前展品、回答当前展品的问题，也可以带您去指定展品。',
        )
        self.declare_parameter('navigation_request_patterns', ['带我去', '我要去', '去看', '导航到'])
        self.declare_parameter('navigation_success_template', '好的，我带您去{destination}。请跟我来。')
        self.declare_parameter('navigation_unknown_text', '我暂时没有这个地点的导航信息，可以先带您去已登记的展品。')
        self.declare_parameter('navigation_direct_match_threshold', 0.92)
        self.declare_parameter('navigation_confirm_match_threshold', 0.72)
        self.declare_parameter(
            'navigation_minimum_candidate_score',
            DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE,
        )
        self.declare_parameter('navigation_confirmation_timeout_sec', 8.0)
        self.declare_parameter('navigation_confirm_yes_patterns', ['是', '对', '没错', '好的', '好', '嗯'])
        self.declare_parameter('navigation_confirm_no_patterns', ['不是', '不对', '不用', '否', '没有'])
        self.declare_parameter('navigation_confirm_template', '您是想去{destination}吗？')
        self.declare_parameter('navigation_confirm_reprompt_text', '请回答是或不是，或者直接说出您想去的展品名称。')
        self.declare_parameter('navigation_confirm_cancel_text', '好的，那请您再说一遍想去的展品名称。')
        self.declare_parameter(
            'dialog_exit_patterns',
            ['先这样', '结束讲解', '结束介绍', '不问了', '不聊了', '没有问题了'],
        )
        self.declare_parameter(
            'dialog_exit_text',
            '好的，如果您想继续了解这件展品，可以再叫我。',
        )
        self.declare_parameter('guide_confirmation_timeout_sec', 20.0)
        self.declare_parameter('pointing_active_window_sec', 8.0)
        self.declare_parameter('pointing_selection_min_confidence', 0.55)
        self.declare_parameter(
            'pointing_intro_patterns',
            ['讲解', '介绍一下', '介绍这个', '讲讲这个', '说说这个', '这是什么'],
        )
        self.declare_parameter(
            'arrival_guide_confirm_template',
            '已经到达{destination}，是否需要我给您讲一讲有关这个展品的介绍？',
        )
        self.declare_parameter(
            'arrival_guide_yes_patterns',
            ['是', '对', '好的', '好', '讲吧', '介绍一下'],
        )
        self.declare_parameter(
            'arrival_guide_no_patterns',
            ['不用了', '不用', '先不用', '不需要', '不了'],
        )
        self.declare_parameter(
            'arrival_guide_accept_text',
            '好的，我来为您介绍。',
        )
        self.declare_parameter(
            'arrival_guide_decline_text',
            '好的，如果您想了解这件展品，可以直接问我。',
        )

        self.asr_topic = self.get_parameter('asr_topic').value
        self.tts_topic = self.get_parameter('tts_topic').value
        self.tts_busy_topic = self.get_parameter('tts_busy_topic').value
        self.tts_control_topic = self.get_parameter('tts_control_topic').value
        self.dialog_state_topic = self.get_parameter('dialog_state_topic').value
        self.dialog_active_topic = self.get_parameter('dialog_active_topic').value
        self.device_state_topic = self.get_parameter('device_state_topic').value
        self.start_speaking_topic = self.get_parameter('start_speaking_topic').value
        self.end_speaking_topic = self.get_parameter('end_speaking_topic').value
        self.ui_select_exhibit_topic = self.get_parameter('ui_select_exhibit_topic').value
        self.device_state_publish_period_sec = max(
            0.1,
            float(self.get_parameter('device_state_publish_period_sec').value),
        )
        self.benchmark_request_topic = self.get_parameter('benchmark_request_topic').value
        self.latency_trace_topic = self.get_parameter('latency_trace_topic').value
        self.tts_trace_topic = self.get_parameter('tts_trace_topic').value
        self.prerecorded_request_topic = self.get_parameter('prerecorded_request_topic').value
        self.prerecorded_enabled = bool(self.get_parameter('prerecorded_enabled').value)
        self.prerecorded_fallback_to_tts = bool(self.get_parameter('prerecorded_fallback_to_tts').value)
        self.prerecorded_catalog_file = str(self.get_parameter('prerecorded_catalog_file').value).strip()
        self.navigation_request_topic = self.get_parameter('navigation_request_topic').value
        self.navigation_status_topic = self.get_parameter('navigation_status_topic').value
        self.arrival_event_topic = self.get_parameter('arrival_event_topic').value
        self.sign_topic = self.get_parameter('sign_topic').value
        self.pointing_selection_topic = self.get_parameter('pointing_selection_topic').value
        configured_api_key = str(self.get_parameter('api_key').value).strip()
        api_key_env = str(self.get_parameter('api_key_env').value).strip()
        self.api_key = configured_api_key or os.environ.get(api_key_env, '').strip()
        self.base_url = str(self.get_parameter('base_url').value).strip()
        self.model = str(self.get_parameter('model').value).strip()
        self.request_timeout_sec = float(self.get_parameter('request_timeout_sec').value)
        self.enable_streaming_response = bool(
            self.get_parameter('enable_streaming_response').value
        )
        self.enable_thinking = bool(self.get_parameter('enable_thinking').value)
        self.max_response_chars = int(self.get_parameter('max_response_chars').value)
        self.max_tts_segment_chars = int(self.get_parameter('max_tts_segment_chars').value)
        self.min_streaming_segment_chars = max(
            1,
            int(self.get_parameter('min_streaming_segment_chars').value),
        )
        self.tts_chars_per_second = float(self.get_parameter('tts_chars_per_second').value)
        self.tts_segment_pause_sec = float(self.get_parameter('tts_segment_pause_sec').value)
        self.asr_resume_margin_sec = float(self.get_parameter('asr_resume_margin_sec').value)
        self.wake_active_window_sec = float(
            self.get_parameter('wake_active_window_sec').value
        )
        self.dialog_active_window_sec = float(
            self.get_parameter('dialog_active_window_sec').value
        )
        self.auto_start_intro_on_arrival = bool(
            self.get_parameter('auto_start_intro_on_arrival').value
        )
        self.expire_guide_session_on_dialog_timeout = bool(
            self.get_parameter('expire_guide_session_on_dialog_timeout').value
        )
        self.silent_on_speaking_entry = bool(
            self.get_parameter('silent_on_speaking_entry').value
        )
        self.temperature = float(self.get_parameter('temperature').value)
        self.dialog_history_turn_limit = max(
            1,
            int(self.get_parameter('dialog_history_turn_limit').value),
        )
        legacy_exhibit_id = str(self.get_parameter('exhibit_id').value).strip()
        legacy_exhibit_name = str(self.get_parameter('exhibit_name').value).strip()
        legacy_exhibit_file = str(self.get_parameter('exhibit_file').value).strip()
        legacy_exhibit_aliases = self.normalize_aliases(self.get_parameter('exhibit_aliases_legacy').value)
        self.no_exhibit_text = str(self.get_parameter('no_exhibit_text').value).strip()
        self.no_exhibit_followup_text = str(self.get_parameter('no_exhibit_followup_text').value).strip()
        self.api_key_missing_text = str(self.get_parameter('api_key_missing_text').value).strip()
        self.gateway_error_text = str(self.get_parameter('gateway_error_text').value).strip()
        self.fallback_intro = str(self.get_parameter('fallback_intro').value).strip()
        self.wake_keywords = self.string_list_parameter('wake_keywords')
        self.wake_ack_texts = self.string_list_parameter('wake_ack_texts')
        self.qa_relevance_reference_patterns = self.string_list_parameter(
            'qa_relevance_reference_patterns'
        )
        self.qa_relevance_intent_patterns = self.string_list_parameter(
            'qa_relevance_intent_patterns'
        )
        self.qa_relevance_standalone_patterns = self.string_list_parameter(
            'qa_relevance_standalone_patterns'
        )
        self.capability_patterns = self.string_list_parameter('capability_patterns')
        self.capability_response_text = str(
            self.get_parameter('capability_response_text').value
        ).strip()
        self.navigation_request_patterns = self.string_list_parameter(
            'navigation_request_patterns'
        )
        self.navigation_success_template = str(
            self.get_parameter('navigation_success_template').value
        ).strip()
        self.navigation_unknown_text = str(self.get_parameter('navigation_unknown_text').value).strip()
        self.navigation_direct_match_threshold = float(
            self.get_parameter('navigation_direct_match_threshold').value
        )
        self.navigation_confirm_match_threshold = float(
            self.get_parameter('navigation_confirm_match_threshold').value
        )
        self.navigation_minimum_candidate_score = float(
            self.get_parameter('navigation_minimum_candidate_score').value
        )
        self.navigation_confirmation_timeout_sec = float(
            self.get_parameter('navigation_confirmation_timeout_sec').value
        )
        self.navigation_confirm_yes_patterns = self.string_list_parameter(
            'navigation_confirm_yes_patterns'
        )
        self.navigation_confirm_no_patterns = self.string_list_parameter(
            'navigation_confirm_no_patterns'
        )
        self.navigation_confirm_template = str(
            self.get_parameter('navigation_confirm_template').value
        ).strip()
        self.navigation_confirm_reprompt_text = str(
            self.get_parameter('navigation_confirm_reprompt_text').value
        ).strip()
        self.navigation_confirm_cancel_text = str(
            self.get_parameter('navigation_confirm_cancel_text').value
        ).strip()
        self.dialog_exit_patterns = self.string_list_parameter('dialog_exit_patterns')
        self.dialog_exit_text = str(
            self.get_parameter('dialog_exit_text').value
        ).strip()
        self.guide_confirmation_timeout_sec = float(
            self.get_parameter('guide_confirmation_timeout_sec').value
        )
        self.pointing_active_window_sec = float(
            self.get_parameter('pointing_active_window_sec').value
        )
        self.pointing_selection_min_confidence = float(
            self.get_parameter('pointing_selection_min_confidence').value
        )
        self.pointing_intro_patterns = self.string_list_parameter(
            'pointing_intro_patterns'
        )
        self.arrival_guide_confirm_template = str(
            self.get_parameter('arrival_guide_confirm_template').value
        ).strip()
        self.arrival_guide_yes_patterns = self.string_list_parameter(
            'arrival_guide_yes_patterns'
        )
        self.arrival_guide_no_patterns = self.string_list_parameter(
            'arrival_guide_no_patterns'
        )
        self.arrival_guide_accept_text = str(
            self.get_parameter('arrival_guide_accept_text').value
        ).strip()
        self.arrival_guide_decline_text = str(
            self.get_parameter('arrival_guide_decline_text').value
        ).strip()
        self.exhibits = self.load_exhibits(
            legacy_exhibit_id,
            legacy_exhibit_name,
            legacy_exhibit_file,
            legacy_exhibit_aliases,
        )
        self.alias_to_exhibit_id = self.build_alias_index(self.exhibits.values())

        self.current_exhibit_id: Optional[str] = None
        self.navigation_target_exhibit_id: Optional[str] = None
        self.request_lock = threading.Lock()
        self.request_running = False
        self.request_generation = 0
        self.ignore_asr_until = 0.0
        self.wake_state_lock = threading.Lock()
        self.wake_active_until = 0.0
        self.dialog_active_until = 0.0
        self.dialog_turn_history = deque(maxlen=self.dialog_history_turn_limit * 2)
        self.last_user_question = ''
        self.last_prompt_kind = 'idle'
        self.tts_state_lock = threading.Lock()
        self.tts_busy_until = 0.0
        self.tts_busy = False
        self.pending_navigation_confirmation: Optional[str] = None
        self.pending_navigation_confirmation_until = 0.0
        self.pending_navigation_confirmation_prompt = ''
        self.pending_guide_confirmation: Optional[str] = None
        self.pending_guide_confirmation_until = 0.0
        self.pending_guide_confirmation_prompt = ''
        self.pending_post_tts_window_sec = 0.0
        self.pending_post_tts_dialog_exhibit_id: Optional[str] = None
        self.pointed_exhibit_id: Optional[str] = None
        self.pointing_active_until = 0.0
        self.latest_pointing_state = 'NO_RESULT'
        self.latest_pointing_source: Optional[str] = None
        self.latest_pointing_confidence = 0.0
        self.latest_pointing_margin: Optional[float] = None
        self.latest_pointing_candidates: list[str] = []
        self.latest_navigation_phase = 'IDLE'
        self.latest_navigation_reason: Optional[str] = None
        self.guide_session_active = False
        self.guide_session_exhibit_id: Optional[str] = None
        self.guide_session_dialog_window_opened = False
        self.arrival_interaction_declined_exhibit_id: Optional[str] = None
        self.guide_completed_exhibit_ids: set[str] = set()
        self.device_state_reason: Optional[str] = None
        self.last_device_state_payload: dict[str, object] = {}
        self.active_tts_trace_id: Optional[str] = None
        self.active_tts_speech_kind: str = 'generic'
        self.first_tts_publish_trace_ids: set[str] = set()
        self.client = self.create_openai_client()
        self.navigation_alias_to_exhibit_id = self.build_navigation_aliases(
            self.exhibits.values()
        )
        self.prerecorded_catalog = self.load_prerecorded_catalog()
        self.wake_ack_index = 0

        self.tts_pub = self.create_publisher(String, self.tts_topic, 10)
        self.prerecorded_pub = self.create_publisher(String, self.prerecorded_request_topic, 10)
        self.tts_busy_pub = self.create_publisher(Bool, self.tts_busy_topic, 10)
        self.tts_control_pub = self.create_publisher(String, self.tts_control_topic, 10)
        self.dialog_state_pub = self.create_publisher(String, self.dialog_state_topic, 10)
        self.dialog_active_pub = self.create_publisher(Bool, self.dialog_active_topic, 10)
        self.device_state_pub = self.create_publisher(String, self.device_state_topic, 10)
        self.latency_trace_pub = self.create_publisher(String, self.latency_trace_topic, 10)
        self.tts_trace_pub = self.create_publisher(String, self.tts_trace_topic, 10)
        self.navigation_request_pub = self.create_publisher(
            String, self.navigation_request_topic, 10
        )
        self.asr_sub = self.create_subscription(String, self.asr_topic, self.on_asr, 10)
        self.benchmark_request_sub = self.create_subscription(
            String,
            self.benchmark_request_topic,
            self.on_benchmark_request,
            10,
        )
        self.navigation_status_sub = self.create_subscription(
            String,
            self.navigation_status_topic,
            self.on_navigation_status,
            10,
        )
        self.arrival_event_sub = self.create_subscription(
            String,
            self.arrival_event_topic,
            self.on_arrival_event,
            10,
        )
        self.sign_sub = self.create_subscription(
            String,
            self.sign_topic,
            self.on_sign,
            10,
        )
        self.pointing_selection_sub = self.create_subscription(
            String,
            self.pointing_selection_topic,
            self.on_pointing_selection,
            10,
        )
        self.start_speaking_sub = self.create_subscription(
            String,
            self.start_speaking_topic,
            self.on_start_speaking,
            10,
        )
        self.end_speaking_sub = self.create_subscription(
            String,
            self.end_speaking_topic,
            self.on_end_speaking,
            10,
        )
        self.ui_select_exhibit_sub = self.create_subscription(
            String,
            self.ui_select_exhibit_topic,
            self.on_ui_select_exhibit,
            10,
        )
        self.device_state_timer = self.create_timer(
            self.device_state_publish_period_sec,
            self.publish_device_state,
        )

        self.get_logger().info(
            f'museum_guide started: asr={self.asr_topic}, '
            f'tts={self.tts_topic}, '
            f'tts_busy={self.tts_busy_topic}, '
            f'tts_control={self.tts_control_topic}, '
            f'dialog_state={self.dialog_state_topic}, dialog_active={self.dialog_active_topic}, '
            f'benchmark_request={self.benchmark_request_topic}, '
            f'latency_trace={self.latency_trace_topic}, tts_trace={self.tts_trace_topic}, '
            f'prerecorded_request={self.prerecorded_request_topic}, '
            f'prerecorded_enabled={self.prerecorded_enabled}, '
            f'device_state={self.device_state_topic}, start_speaking={self.start_speaking_topic}, '
            f'end_speaking={self.end_speaking_topic}, '
            f'ui_select_exhibit={self.ui_select_exhibit_topic}, '
            f'navigation_request={self.navigation_request_topic}, sign={self.sign_topic}, '
            f'pointing_selection={self.pointing_selection_topic}, '
            f'navigation_status={self.navigation_status_topic}, arrival_event={self.arrival_event_topic}, '
            f'model={self.model}, streaming={self.enable_streaming_response}, '
            f'thinking={self.enable_thinking}, exhibits={len(self.exhibits)}'
        )
        self.publish_dialog_state()
        self.publish_device_state()

    def create_openai_client(self):
        if OpenAI is None:
            self.get_logger().warn('openai Python package is not installed; using fallback narration only')
            return None
        if not self.api_key:
            self.get_logger().warn('API key is empty; using fallback narration until configured')
            return None
        return OpenAI(api_key=self.api_key, base_url=self.base_url, timeout=self.request_timeout_sec)

    def load_exhibits(
        self,
        legacy_exhibit_id: str,
        legacy_exhibit_name: str,
        legacy_exhibit_file: str,
        legacy_exhibit_aliases: Set[str],
    ) -> Dict[str, Exhibit]:
        exhibit_ids = self.string_list_parameter('exhibit_ids')
        exhibit_names = self.string_list_parameter('exhibit_names')
        exhibit_files = self.string_list_parameter('exhibit_files')
        exhibit_aliases = self.string_list_parameter('exhibit_aliases')
        fallback_intros = self.string_list_parameter('fallback_intros')

        exhibits: Dict[str, Exhibit] = {}
        for index, exhibit_id in enumerate(exhibit_ids):
            exhibit_id = exhibit_id.strip()
            if not exhibit_id:
                continue
            name = self.list_value_or_default(exhibit_names, index, exhibit_id)
            exhibit_file = self.list_value_or_default(exhibit_files, index, legacy_exhibit_file)
            alias_text = self.list_value_or_default(exhibit_aliases, index, '')
            aliases = self.normalize_aliases(self.split_alias_text(alias_text))
            aliases.add(exhibit_id)
            if exhibit_id == legacy_exhibit_id:
                aliases.update(legacy_exhibit_aliases)
            fallback_intro = self.list_value_or_default(fallback_intros, index, self.fallback_intro)
            context = self.load_exhibit_context(exhibit_file, fallback_intro)
            exhibits[exhibit_id] = Exhibit(
                exhibit_id=exhibit_id,
                name=name,
                context=context,
                aliases=aliases,
                fallback_intro=fallback_intro,
            )

        if exhibits:
            return exhibits

        aliases = set(legacy_exhibit_aliases)
        aliases.add(legacy_exhibit_id)
        return {
            legacy_exhibit_id: Exhibit(
                exhibit_id=legacy_exhibit_id,
                name=legacy_exhibit_name,
                context=self.load_exhibit_context(legacy_exhibit_file, self.fallback_intro),
                aliases=aliases,
                fallback_intro=self.fallback_intro,
            )
        }

    def load_exhibit_context(self, exhibit_file: str, fallback_intro: str) -> str:
        path = Path(exhibit_file)
        if not path.is_absolute():
            package_share = Path(get_package_share_directory('museum_guide'))
            path = package_share / exhibit_file
        try:
            return path.read_text(encoding='utf-8').strip()
        except OSError as exc:
            self.get_logger().error(f'failed to read exhibit file {path}: {exc}')
            return fallback_intro

    def string_list_parameter(self, name: str) -> List[str]:
        value = self.get_parameter(name).value
        if isinstance(value, str):
            return [value] if value.strip() else []
        if isinstance(value, Iterable):
            return [str(item).strip() for item in value if str(item).strip()]
        return []

    @staticmethod
    def list_value_or_default(values: List[str], index: int, default: str) -> str:
        if index < len(values) and values[index].strip():
            return values[index].strip()
        return default

    @staticmethod
    def split_alias_text(text: str) -> List[str]:
        return [part.strip() for part in re.split(r'[|,]', text) if part.strip()]

    @staticmethod
    def normalize_aliases(values: Iterable[str]) -> Set[str]:
        aliases: Set[str] = set()
        for value in values:
            text = str(value).strip()
            if text:
                aliases.add(text)
        return aliases

    @staticmethod
    def new_trace_id() -> str:
        return uuid.uuid4().hex

    def load_prerecorded_catalog(self) -> PreRecordedCatalog | None:
        if not self.prerecorded_catalog_file:
            return None
        try:
            catalog = load_catalog(self.prerecorded_catalog_file)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'failed to load prerecorded catalog: {exc}')
            return None
        self.get_logger().info(f'loaded {len(catalog.responses)} prerecorded response(s)')
        return catalog

    def publish_latency_event(self, trace_id: str, event: str, **payload) -> None:
        if not trace_id:
            return
        msg = String()
        msg.data = json.dumps(
            {
                'trace_id': trace_id,
                'event': event,
                'monotonic_ns': time.monotonic_ns(),
                'wall_time_ns': time.time_ns(),
                **payload,
            },
            ensure_ascii=False,
            sort_keys=True,
        )
        self.latency_trace_pub.publish(msg)

    def publish_tts_trace(
        self,
        trace_id: str,
        *,
        segment_index: int,
        segment_count: int,
        text: str,
        speech_kind: str,
    ) -> None:
        if not trace_id:
            return
        msg = String()
        msg.data = json.dumps(
            {
                'trace_id': trace_id,
                'segment_index': segment_index,
                'segment_count': segment_count,
                'text': text,
                'speech_kind': speech_kind,
                'monotonic_ns': time.monotonic_ns(),
                'wall_time_ns': time.time_ns(),
            },
            ensure_ascii=False,
            sort_keys=True,
        )
        self.tts_trace_pub.publish(msg)

    def parse_benchmark_request(self, payload: str) -> Optional[dict]:
        text = payload.strip()
        if not text:
            return None
        request = {
            'trace_id': self.new_trace_id(),
            'question': text,
            'exhibit_id': None,
            'streaming_enabled': None,
            'response_mode': 'dynamic_tts',
            'forced_response_id': None,
        }
        try:
            parsed = json.loads(text)
        except json.JSONDecodeError:
            parsed = None
        if not isinstance(parsed, dict):
            return request
        question = str(parsed.get('question') or '').strip()
        if not question:
            return None
        request['question'] = question
        request['trace_id'] = str(parsed.get('trace_id') or request['trace_id']).strip() or request['trace_id']
        exhibit_id = str(parsed.get('exhibit_id') or '').strip()
        request['exhibit_id'] = exhibit_id or None
        streaming_enabled = parsed.get('streaming_enabled')
        if isinstance(streaming_enabled, bool):
            request['streaming_enabled'] = streaming_enabled
        response_mode = str(parsed.get('response_mode') or '').strip()
        if response_mode:
            request['response_mode'] = response_mode
        forced_response_id = str(parsed.get('forced_response_id') or '').strip()
        if forced_response_id:
            request['forced_response_id'] = forced_response_id
        return request

    def on_benchmark_request(self, msg: String) -> None:
        request = self.parse_benchmark_request(msg.data)
        if request is None:
            self.get_logger().warn(f'ignored malformed benchmark request: {msg.data!r}')
            return
        question = self.clean_asr_text(str(request['question']), min_length=2)
        if not question:
            self.get_logger().warn(f'ignored short benchmark request: {msg.data!r}')
            return
        trace_id = str(request['trace_id'])
        exhibit_id = request['exhibit_id']
        response_mode = str(request.get('response_mode') or 'dynamic_tts')
        forced_response_id = request.get('forced_response_id')
        if exhibit_id:
            self.clear_guide_confirmation()
            self.set_current_exhibit_context(exhibit_id, source='benchmark_request')
            self.set_navigation_target_exhibit(None, source='benchmark_request')
        self.publish_latency_event(
            trace_id,
            'command_received',
            source='benchmark_request',
            question=question,
            exhibit_id=exhibit_id,
            streaming_enabled=request['streaming_enabled'],
            response_mode=response_mode,
            forced_response_id=forced_response_id,
        )
        self.publish_latency_event(
            trace_id,
            'command_accepted',
            source='benchmark_request',
            question=question,
        )
        if response_mode == 'prerecorded':
            if not forced_response_id:
                self.get_logger().error('prerecorded benchmark mode requires forced_response_id')
                self.publish_latency_event(trace_id, 'request_failed', error='missing forced_response_id')
                return
            self.play_prerecorded_response_by_id(
                str(forced_response_id),
                trace_id=trace_id,
                allow_tts_fallback=False,
            )
            return
        self.handle_question(
            question,
            trace_id=trace_id,
            command_source='benchmark_request',
            streaming_enabled=request['streaming_enabled'],
        )

    @staticmethod
    def build_alias_index(exhibits: Iterable[Exhibit]) -> Dict[str, str]:
        alias_index: Dict[str, str] = {}
        for exhibit in exhibits:
            for alias in exhibit.aliases:
                alias_index[alias] = exhibit.exhibit_id
                alias_index[alias.lower()] = exhibit.exhibit_id
        return alias_index

    @staticmethod
    def build_navigation_aliases(exhibits: Iterable[Exhibit]) -> Dict[str, str]:
        aliases: Dict[str, str] = {}
        for exhibit in exhibits:
            for alias in exhibit.aliases | {exhibit.exhibit_id, exhibit.name}:
                normalized = normalize_text(alias)
                if normalized:
                    aliases[normalized] = exhibit.exhibit_id
        return aliases

    def exhibit_alias_hint(self, exhibit: Exhibit) -> str:
        aliases = sorted(
            alias
            for alias in exhibit.aliases
            if alias and alias != exhibit.exhibit_id
        )
        if not aliases:
            return '无'
        return '、'.join(aliases[:12])

    def tts_style_rules(self, exhibit: Exhibit) -> str:
        return (
            '语音播报规则：\n'
            '一、所有数字必须写成中文汉字读法，不要输出阿拉伯数字。例如：一九六五年、八百三十二点八四千克、五十五点七厘米。\n'
            '二、不要输出英文字母单位，cm 写作厘米，kg 写作千克，g 写作克，m 写作米。\n'
            '三、如果游客问题里出现同音、错字、拼音或英文误识别，请优先按当前展品理解。\n'
            f'四、当前展品“{exhibit.name}”的常见别名和误识别包括：{self.exhibit_alias_hint(exhibit)}。\n'
        )

    def clear_dialog_history(self) -> None:
        self.dialog_turn_history.clear()
        self.last_user_question = ''

    def current_context_exhibit_id(self) -> Optional[str]:
        if self.navigation_target_exhibit_id in self.exhibits:
            return self.navigation_target_exhibit_id
        return self.current_exhibit_id

    def current_context_exhibit(self) -> Optional[Exhibit]:
        exhibit_id = self.current_context_exhibit_id()
        if exhibit_id is None:
            return None
        return self.exhibits.get(exhibit_id)

    def current_pointed_exhibit_id(self) -> Optional[str]:
        if self.pointed_exhibit_id not in self.exhibits:
            return None
        if time.monotonic() >= self.pointing_active_until:
            return None
        return self.pointed_exhibit_id

    def current_pointed_exhibit(self) -> Optional[Exhibit]:
        exhibit_id = self.current_pointed_exhibit_id()
        if exhibit_id is None:
            return None
        return self.exhibits.get(exhibit_id)

    def pointing_window_is_active(self) -> bool:
        return self.current_pointed_exhibit_id() is not None

    def set_pointed_exhibit(
        self,
        exhibit_id: Optional[str],
        *,
        source: str,
        duration_sec: Optional[float] = None,
    ) -> None:
        normalized_id = exhibit_id if exhibit_id in self.exhibits else None
        previous_id = self.current_pointed_exhibit_id()
        self.pointed_exhibit_id = normalized_id
        if normalized_id is None:
            self.pointing_active_until = 0.0
        else:
            window_sec = max(
                duration_sec if duration_sec is not None else self.pointing_active_window_sec,
                0.0,
            )
            self.pointing_active_until = time.monotonic() + window_sec
        current_id = self.current_pointed_exhibit_id()
        if previous_id != current_id:
            self.get_logger().info(
                f'pointing candidate changed via {source}: {previous_id!r} -> {current_id!r}'
            )
        self.publish_dialog_state()

    def clear_pointed_exhibit(self, *, source: str) -> None:
        if self.pointed_exhibit_id is None and self.pointing_active_until <= 0.0:
            return
        self.set_pointed_exhibit(None, source=source, duration_sec=0.0)

    def _on_context_changed(
        self,
        previous_context_id: Optional[str],
        source: str,
    ) -> None:
        current_context_id = self.current_context_exhibit_id()
        if previous_context_id == current_context_id:
            self.publish_dialog_state()
            return
        self.get_logger().info(
            f'dialog context changed via {source}: '
            f'{previous_context_id!r} -> {current_context_id!r}'
        )
        self.clear_dialog_history()
        self.dialog_active_until = 0.0
        self.end_guide_session(source=f'context_changed:{source}')
        self.clear_navigation_confirmation()
        self.clear_guide_confirmation()
        self.publish_dialog_state()

    def set_current_exhibit_context(self, exhibit_id: Optional[str], *, source: str) -> None:
        previous_context_id = self.current_context_exhibit_id()
        self.current_exhibit_id = exhibit_id if exhibit_id in self.exhibits else None
        self._on_context_changed(previous_context_id, source)

    def set_navigation_target_exhibit(self, exhibit_id: Optional[str], *, source: str) -> None:
        previous_context_id = self.current_context_exhibit_id()
        self.navigation_target_exhibit_id = exhibit_id if exhibit_id in self.exhibits else None
        self._on_context_changed(previous_context_id, source)

    def append_dialog_turn(self, role: str, text: str) -> None:
        normalized = text.strip()
        if not normalized:
            return
        self.dialog_turn_history.append({'role': role, 'content': normalized})
        if role == 'user':
            self.last_user_question = normalized
        self.publish_dialog_state()

    def dialog_window_is_active(self) -> bool:
        return time.monotonic() < self.dialog_active_until

    def dialog_session_is_active(self) -> bool:
        return (
            self.dialog_window_is_active()
            or self.navigation_confirmation_is_active()
            or self.guide_confirmation_is_active()
            or self.pending_post_tts_dialog_exhibit_id is not None
        )

    def direct_input_is_active(self) -> bool:
        return (
            self.wake_window_is_active()
            or self.pointing_window_is_active()
            or self.dialog_window_is_active()
            or self.navigation_confirmation_is_active()
            or self.guide_confirmation_is_active()
        )

    def enter_direct_window(self, duration_sec: float) -> None:
        active_until = time.monotonic() + max(duration_sec, 0.0)
        with self.wake_state_lock:
            self.wake_active_until = max(self.wake_active_until, active_until)
        self.publish_dialog_state()

    def enter_wake_window(self) -> None:
        self.enter_direct_window(self.wake_active_window_sec)

    def open_dialog_window(self, exhibit_id: str, duration_sec: Optional[float] = None) -> None:
        if exhibit_id not in self.exhibits:
            return
        active_until = time.monotonic() + max(
            duration_sec if duration_sec is not None else self.dialog_active_window_sec,
            0.0,
        )
        self.dialog_active_until = max(self.dialog_active_until, active_until)
        if self.current_exhibit_id is None:
            self.current_exhibit_id = exhibit_id
        if self.guide_session_active and self.guide_session_exhibit_id == exhibit_id:
            self.guide_session_dialog_window_opened = True
        self.publish_dialog_state()

    def schedule_post_tts_window(
        self,
        duration_sec: float,
        *,
        dialog_exhibit_id: Optional[str] = None,
    ) -> None:
        self.pending_post_tts_window_sec = max(
            self.pending_post_tts_window_sec,
            max(duration_sec, 0.0),
        )
        if dialog_exhibit_id in self.exhibits:
            self.pending_post_tts_dialog_exhibit_id = dialog_exhibit_id
        self.publish_dialog_state()

    def publish_dialog_state(self) -> None:
        current_exhibit = self.current_exhibit()
        context_exhibit = self.current_context_exhibit()
        pointed_exhibit = self.current_pointed_exhibit()
        dialog_active = self.dialog_session_is_active()
        payload = {
            'dialog_active': dialog_active,
            'current_exhibit_id': current_exhibit.exhibit_id if current_exhibit else None,
            'current_exhibit_name': current_exhibit.name if current_exhibit else None,
            'context_exhibit_id': context_exhibit.exhibit_id if context_exhibit else None,
            'context_exhibit_name': context_exhibit.name if context_exhibit else None,
            'pointed_exhibit_id': pointed_exhibit.exhibit_id if pointed_exhibit else None,
            'pointed_exhibit_name': pointed_exhibit.name if pointed_exhibit else None,
            'pointing_window_active': self.pointing_window_is_active(),
            'pointing_state': self.latest_pointing_state,
            'pointing_source': self.latest_pointing_source,
            'pointing_confidence': self.latest_pointing_confidence,
            'pointing_margin': self.latest_pointing_margin,
            'pointing_candidate_ids': list(self.latest_pointing_candidates),
            'navigation_target_exhibit_id': self.navigation_target_exhibit_id,
            'turn_count': len(self.dialog_turn_history),
            'last_user_question': self.last_user_question,
            'last_prompt_kind': self.last_prompt_kind,
            'dialog_window_active': self.dialog_window_is_active(),
            'wake_window_active': self.wake_window_is_active(),
            'pending_navigation_confirmation': self.pending_navigation_confirmation,
            'pending_guide_confirmation': self.pending_guide_confirmation,
        }
        state_msg = String()
        state_msg.data = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        self.dialog_state_pub.publish(state_msg)
        active_msg = Bool()
        active_msg.data = dialog_active
        self.dialog_active_pub.publish(active_msg)
        self.publish_device_state()

    def start_guide_session(self, exhibit_id: str, *, source: str) -> None:
        if exhibit_id not in self.exhibits:
            return
        self.guide_session_active = True
        self.guide_session_exhibit_id = exhibit_id
        self.guide_session_dialog_window_opened = False
        self.device_state_reason = None
        self.get_logger().info(f'guide session started via {source}: {exhibit_id}')
        self.publish_device_state()

    def end_guide_session(self, *, source: str) -> None:
        if not self.guide_session_active and self.guide_session_exhibit_id is None:
            return
        self.get_logger().info(f'guide session ended via {source}: {self.guide_session_exhibit_id}')
        self.guide_session_active = False
        self.guide_session_exhibit_id = None
        self.guide_session_dialog_window_opened = False
        self.publish_device_state()

    def _expire_guide_session_if_needed(self) -> None:
        if not self.guide_session_active:
            return
        if not self.expire_guide_session_on_dialog_timeout:
            return
        if self.request_running or self.tts_busy or self.pending_post_tts_dialog_exhibit_id is not None:
            return
        if self.guide_session_dialog_window_opened and not self.dialog_window_is_active():
            self.end_guide_session(source='dialog_window_expired')

    def guide_status_text(self, state: str, exhibit: Optional[Exhibit]) -> str:
        exhibit_name = exhibit.name if exhibit is not None else ''
        if state == 'MOVING':
            return f'前往{exhibit_name}中' if exhibit_name else '移动中'
        if state == 'ARRIVED':
            return f'已到达{exhibit_name}，可开始讲解' if exhibit_name else '已到达，可开始讲解'
        if state == 'SPEAKING':
            return f'正在讲解{exhibit_name}' if exhibit_name else '正在讲解'
        return '等待导览'

    def current_device_state(self) -> dict[str, object]:
        self._expire_guide_session_if_needed()
        navigation_phase = (self.latest_navigation_phase or 'IDLE').upper()
        context_exhibit = self.current_context_exhibit()
        context_exhibit_id = context_exhibit.exhibit_id if context_exhibit else None
        pointed_exhibit = self.current_pointed_exhibit()
        reason = self.device_state_reason or self.latest_navigation_reason

        if navigation_phase in {'PLANNING', 'MOVING'}:
            state = 'MOVING'
        elif self.guide_session_active and context_exhibit is not None:
            state = 'SPEAKING'
        elif navigation_phase == 'ARRIVED' and context_exhibit is not None:
            state = 'ARRIVED'
        elif navigation_phase in {'FAILED', 'CANCELLED'}:
            state = 'IDLE'
        elif context_exhibit is None:
            state = 'IDLE'
        else:
            state = 'IDLE'

        can_start_speaking = (
            state == 'ARRIVED'
            and context_exhibit is not None
            and context_exhibit_id not in self.guide_completed_exhibit_ids
        )
        gesture_enabled = state in {'ARRIVED', 'SPEAKING'}
        payload = {
            'state': state,
            'navigation_phase': navigation_phase,
            'current_exhibit_id': context_exhibit_id,
            'current_exhibit_name': context_exhibit.name if context_exhibit else None,
            'pointed_exhibit_id': pointed_exhibit.exhibit_id if pointed_exhibit else None,
            'pointed_exhibit_name': pointed_exhibit.name if pointed_exhibit else None,
            'navigation_target_exhibit_id': self.navigation_target_exhibit_id,
            'can_start_speaking': can_start_speaking,
            'gesture_enabled': gesture_enabled,
            'pointing_window_active': self.pointing_window_is_active(),
            'pointing_state': self.latest_pointing_state,
            'pointing_source': self.latest_pointing_source,
            'pointing_confidence': self.latest_pointing_confidence,
            'pointing_margin': self.latest_pointing_margin,
            'pointing_candidate_ids': list(self.latest_pointing_candidates),
            'dialog_active': self.dialog_session_is_active(),
            'pending_guide_confirmation': self.pending_guide_confirmation,
            'guide_session_active': state == 'SPEAKING',
            'reason': reason,
            'last_prompt_kind': self.last_prompt_kind,
            'guide_status_text': self.guide_status_text(state, context_exhibit),
        }
        return payload

    @staticmethod
    def device_state_log_snapshot(payload: dict[str, object]) -> dict[str, object]:
        return {
            'state': payload.get('state'),
            'navigation_phase': payload.get('navigation_phase'),
            'current_exhibit_id': payload.get('current_exhibit_id'),
            'pointed_exhibit_id': payload.get('pointed_exhibit_id'),
            'can_start_speaking': payload.get('can_start_speaking'),
            'guide_session_active': payload.get('guide_session_active'),
            'pointing_window_active': payload.get('pointing_window_active'),
            'pointing_state': payload.get('pointing_state'),
            'pending_guide_confirmation': payload.get('pending_guide_confirmation'),
            'reason': payload.get('reason'),
            'guide_status_text': payload.get('guide_status_text'),
        }

    def publish_device_state(self) -> None:
        payload = self.current_device_state()
        previous_snapshot = self.device_state_log_snapshot(self.last_device_state_payload)
        current_snapshot = self.device_state_log_snapshot(payload)
        if current_snapshot != previous_snapshot:
            self.get_logger().info(
                'device_state changed: %s'
                % json.dumps(current_snapshot, ensure_ascii=False, sort_keys=True)
            )
        self.last_device_state_payload = payload
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        self.device_state_pub.publish(msg)

    def parse_pointing_sign(self, payload: str) -> Optional[Exhibit]:
        text = payload.strip()
        if not text:
            return None
        exhibit_id = text
        prefix = 'EXHIBIT:'
        if text.upper().startswith(prefix):
            exhibit_id = text[len(prefix):].strip()
        exhibit = self.exhibits.get(exhibit_id)
        if exhibit is not None:
            return exhibit
        return self.find_exhibit_by_payload(exhibit_id)

    def parse_pointing_selection(self, payload: str) -> Optional[dict[str, Any]]:
        text = payload.strip()
        if not text:
            return None
        try:
            parsed = json.loads(text)
        except json.JSONDecodeError:
            return None
        if not isinstance(parsed, dict):
            return None
        state = str(parsed.get('state') or '').strip().upper()
        if not state:
            return None
        selected_exhibit_id = str(parsed.get('selected_exhibit_id') or '').strip() or None
        confidence_raw = parsed.get('confidence', 0.0)
        margin_raw = parsed.get('margin')
        source = str(parsed.get('source') or '').strip() or None
        candidates_raw = parsed.get('candidates')
        candidate_ids: list[str] = []
        if isinstance(candidates_raw, list):
            for item in candidates_raw:
                if not isinstance(item, dict):
                    continue
                exhibit_id = str(item.get('exhibit_id') or '').strip()
                if exhibit_id:
                    candidate_ids.append(exhibit_id)
        try:
            confidence = max(0.0, min(1.0, float(confidence_raw)))
        except (TypeError, ValueError):
            confidence = 0.0
        try:
            margin = None if margin_raw is None else max(0.0, min(1.0, float(margin_raw)))
        except (TypeError, ValueError):
            margin = None
        return {
            'state': state,
            'selected_exhibit_id': selected_exhibit_id,
            'confidence': confidence,
            'margin': margin,
            'source': source,
            'candidate_ids': candidate_ids,
        }

    def on_pointing_selection(self, msg: String) -> None:
        payload = self.parse_pointing_selection(msg.data)
        if payload is None:
            self.get_logger().warn(f'ignored malformed pointing selection payload: {msg.data[:160]!r}')
            return
        self.latest_pointing_state = str(payload['state'])
        self.latest_pointing_confidence = float(payload['confidence'])
        self.latest_pointing_source = payload['source'] if isinstance(payload['source'], str) else None
        self.latest_pointing_margin = payload['margin'] if isinstance(payload['margin'], float) else None
        self.latest_pointing_candidates = list(payload['candidate_ids'])

        device_state = str(self.current_device_state().get('state') or 'IDLE')
        if device_state in {'MOVING', 'SPEAKING'}:
            self.publish_dialog_state()
            return

        state = self.latest_pointing_state
        selected_exhibit_id = payload['selected_exhibit_id']
        if state == 'AMBIGUOUS':
            self.clear_pointed_exhibit(source='pointing_selection:ambiguous')
            return
        if state not in {'CANDIDATE', 'CONFIRMED'}:
            self.publish_dialog_state()
            return
        if not isinstance(selected_exhibit_id, str) or selected_exhibit_id not in self.exhibits:
            self.publish_dialog_state()
            return
        if self.latest_pointing_confidence < self.pointing_selection_min_confidence:
            self.publish_dialog_state()
            return
        self.set_pointed_exhibit(
            selected_exhibit_id,
            source=f'pointing_selection:{state.lower()}',
            duration_sec=self.pointing_active_window_sec,
        )

    def on_sign(self, msg: String) -> None:
        exhibit = self.parse_pointing_sign(msg.data)
        if exhibit is None:
            self.get_logger().warn(f'ignored malformed pointing sign payload: {msg.data!r}')
            return
        device_state = str(self.current_device_state().get('state') or 'IDLE')
        if device_state == 'MOVING':
            self.get_logger().info(
                f'ignored pointing sign while moving: {exhibit.exhibit_id}'
            )
            return
        if device_state == 'SPEAKING':
            self.get_logger().info(
                f'ignored pointing sign during active guide session: {exhibit.exhibit_id}'
            )
            return
        self.set_pointed_exhibit(exhibit.exhibit_id, source='pointing_sign')

    def on_navigation_status(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            self.latest_navigation_phase = 'IDLE'
            self.latest_navigation_reason = None
            self.device_state_reason = None
            self.clear_pointed_exhibit(source='navigation_status:empty')
            self.set_navigation_target_exhibit(None, source='navigation_status:empty')
            return
        try:
            payload = json.loads(text)
        except json.JSONDecodeError:
            self.get_logger().warn(f'failed to parse navigation status JSON: {text[:120]}')
            return
        phase = str(payload.get('phase') or '').strip().upper()
        active_exhibit_id = str(payload.get('active_exhibit_id') or '').strip()
        self.latest_navigation_phase = phase or 'IDLE'
        reason = str(payload.get('failure_reason') or payload.get('message') or '').strip()
        self.latest_navigation_reason = reason or None
        self.device_state_reason = None
        if phase in {'PLANNING', 'MOVING'} and active_exhibit_id:
            self.arrival_interaction_declined_exhibit_id = None
            self.clear_pointed_exhibit(source=f'navigation_status:{phase}')
            self.end_guide_session(source=f'navigation_status:{phase}')
            self.set_navigation_target_exhibit(
                active_exhibit_id,
                source=f'navigation_status:{phase}',
            )
            return
        if phase == 'ARRIVED' and active_exhibit_id in self.exhibits:
            if active_exhibit_id == self.arrival_interaction_declined_exhibit_id:
                self.current_exhibit_id = None
                self.navigation_target_exhibit_id = None
                self.clear_pointed_exhibit(source='navigation_status:ARRIVED')
                self.publish_dialog_state()
                return
            self.clear_pointed_exhibit(source='navigation_status:ARRIVED')
            self.set_current_exhibit_context(active_exhibit_id, source='navigation_status:ARRIVED')
            self.set_navigation_target_exhibit(None, source='navigation_status:ARRIVED')
            return
        if phase in {'FAILED', 'CANCELLED'}:
            self.clear_pointed_exhibit(source=f'navigation_status:{phase}')
            self.end_guide_session(source=f'navigation_status:{phase}')
        self.set_navigation_target_exhibit(None, source=f'navigation_status:{phase or "none"}')

    def parse_arrival_event(self, payload: str) -> Optional[Exhibit]:
        stripped = payload.strip()
        if not stripped:
            return None
        exhibit_id = stripped
        try:
            parsed = json.loads(stripped)
        except json.JSONDecodeError:
            parsed = None
        if isinstance(parsed, dict):
            exhibit_id = str(parsed.get('exhibit_id') or '').strip() or stripped
        exhibit = self.exhibits.get(exhibit_id)
        if exhibit is not None:
            return exhibit
        return self.find_exhibit_by_payload(exhibit_id)

    def publish_navigation_request(self, exhibit_id: str) -> None:
        self.set_navigation_target_exhibit(exhibit_id, source='voice_navigation_request')
        msg = String()
        msg.data = exhibit_id
        self.navigation_request_pub.publish(msg)
        self.get_logger().info(f'published navigation request: {exhibit_id}')
        self.publish_dialog_state()

    def accept_navigation_request(self, exhibit_id: str, *, source: str) -> bool:
        exhibit = self.exhibits.get(exhibit_id)
        if exhibit is None:
            self.get_logger().warn(f'ignored navigation request from {source}: unknown exhibit {exhibit_id!r}')
            return False
        if str(self.current_device_state().get('state') or 'IDLE') == 'SPEAKING':
            self.interrupt_current_output(reason=source, preempt_request=True)
        self.latest_navigation_phase = 'PLANNING'
        self.latest_navigation_reason = None
        self.device_state_reason = None
        self.arrival_interaction_declined_exhibit_id = None
        self.clear_navigation_confirmation()
        self.clear_guide_confirmation()
        self.last_prompt_kind = 'navigation'
        self.publish_navigation_request(exhibit_id)
        self.schedule_post_tts_window(
            self.dialog_active_window_sec,
            dialog_exhibit_id=exhibit_id,
        )
        self.publish_dialog_state()
        response_text = self.navigation_success_template.format(destination=exhibit.name)
        if not self.try_play_prerecorded_by_text(response_text, speech_kind='navigation'):
            self.speak(response_text)
        return True

    def find_exhibit_by_payload(self, payload: str) -> Optional[Exhibit]:
        candidates = [payload, payload.lower()]
        for candidate in candidates:
            exhibit_id = self.alias_to_exhibit_id.get(candidate)
            if exhibit_id:
                return self.exhibits.get(exhibit_id)
        return None

    def current_exhibit(self) -> Optional[Exhibit]:
        if self.current_exhibit_id is None:
            return None
        return self.exhibits.get(self.current_exhibit_id)

    def on_arrival_event(self, msg: String) -> None:
        exhibit = self.parse_arrival_event(msg.data)
        if exhibit is None:
            self.get_logger().warn(f'ignored malformed arrival event: {msg.data!r}')
            return
        self.get_logger().info(
            f'arrival event activated exhibit {exhibit.exhibit_id}: {exhibit.name}'
        )
        self.set_current_exhibit_context(exhibit.exhibit_id, source='arrival_event')
        self.set_navigation_target_exhibit(None, source='arrival_event')
        self.clear_pointed_exhibit(source='arrival_event')
        self.arrival_interaction_declined_exhibit_id = None
        self.latest_navigation_phase = 'ARRIVED'
        self.latest_navigation_reason = None
        self.device_state_reason = None
        self.clear_guide_confirmation()
        if exhibit.exhibit_id in self.guide_completed_exhibit_ids:
            self.last_prompt_kind = 'guide_choice_suppressed'
            self.publish_dialog_state()
            return
        if self.auto_start_intro_on_arrival:
            self.last_prompt_kind = 'guide_intro_auto'
            self.guide_completed_exhibit_ids.add(exhibit.exhibit_id)
            self.publish_dialog_state()
            self.start_intro_for_exhibit(
                exhibit,
                source='arrival_event:auto',
                announce_accept=False,
            )
            return
        self.last_prompt_kind = 'guide_choice_prompt'
        self.publish_dialog_state()
        prompt = self.arrival_guide_confirm_template.format(destination=exhibit.name)
        if not self.try_play_prerecorded_by_text(prompt, speech_kind='guide_choice_prompt'):
            self.speak(prompt)

    def on_ui_select_exhibit(self, msg: String) -> None:
        payload = msg.data.strip()
        if not payload:
            self.get_logger().warn('ignored empty ui_select_exhibit request')
            return
        exhibit = self.exhibits.get(payload) or self.find_exhibit_by_payload(payload)
        if exhibit is None:
            self.get_logger().warn(f'ignored ui_select_exhibit request for unknown exhibit: {payload!r}')
            return
        self.accept_navigation_request(exhibit.exhibit_id, source='ui_select_exhibit')

    def on_start_speaking(self, msg: String) -> None:
        payload = msg.data.strip()
        if payload != 'current_exhibit':
            self.device_state_reason = f'unsupported start_speaking payload: {payload or "empty"}'
            self.get_logger().warn(self.device_state_reason)
            self.publish_device_state()
            return

        state = self.current_device_state()
        if state.get('state') == 'SPEAKING':
            self.get_logger().info('start_speaking ignored because guide session is already active')
            self.publish_device_state()
            return
        if state.get('state') != 'ARRIVED' or not state.get('current_exhibit_id'):
            self.device_state_reason = f'start_speaking rejected while device_state={state.get("state")}'
            self.get_logger().warn(self.device_state_reason)
            self.publish_device_state()
            return

        exhibit_id = str(state['current_exhibit_id'])
        exhibit = self.exhibits.get(exhibit_id)
        if exhibit is None:
            self.device_state_reason = f'start_speaking rejected for unknown exhibit: {exhibit_id}'
            self.get_logger().warn(self.device_state_reason)
            self.publish_device_state()
            return
        self.arrival_interaction_declined_exhibit_id = None
        self.guide_completed_exhibit_ids.add(exhibit_id)
        self.start_intro_for_exhibit(exhibit, source='start_speaking')

    def on_end_speaking(self, msg: String) -> None:
        payload = msg.data.strip()
        if payload and payload not in {'current_exhibit', 'decline_current_exhibit'}:
            self.device_state_reason = f'unsupported end_speaking payload: {payload}'
            self.get_logger().warn(self.device_state_reason)
            self.publish_device_state()
            return
        state = self.current_device_state()
        exhibit_id = str(state.get('current_exhibit_id') or '').strip()
        if payload == 'decline_current_exhibit':
            if exhibit_id:
                self.guide_completed_exhibit_ids.add(exhibit_id)
                self.arrival_interaction_declined_exhibit_id = exhibit_id
            self.dialog_active_until = 0.0
            self.clear_dialog_history()
            self.clear_guide_confirmation()
            self.pending_post_tts_window_sec = 0.0
            self.pending_post_tts_dialog_exhibit_id = None
            self.clear_pointed_exhibit(source='decline_current_exhibit')
            self.end_guide_session(source='decline_current_exhibit')
            self.current_exhibit_id = None
            self.navigation_target_exhibit_id = None
            self.last_prompt_kind = 'guide_intro_decline'
            self.device_state_reason = None
            self.publish_dialog_state()
            if not self.try_play_prerecorded_by_text(self.arrival_guide_decline_text, speech_kind='guide_intro_decline'):
                self.speak(self.arrival_guide_decline_text)
            return
        if exhibit_id:
            self.arrival_interaction_declined_exhibit_id = exhibit_id
            self.guide_completed_exhibit_ids.add(exhibit_id)
        self.dialog_active_until = 0.0
        self.clear_dialog_history()
        self.clear_guide_confirmation()
        self.pending_post_tts_window_sec = 0.0
        self.pending_post_tts_dialog_exhibit_id = None
        self.clear_pointed_exhibit(source='end_speaking')
        self.end_guide_session(source='end_speaking')
        self.current_exhibit_id = None
        self.navigation_target_exhibit_id = None
        self.last_prompt_kind = 'guide_exit'
        self.device_state_reason = None
        self.publish_dialog_state()

    def start_intro_for_exhibit(
        self,
        exhibit: Exhibit,
        *,
        source: str,
        announce_accept: bool = True,
    ) -> None:
        self.clear_guide_confirmation()
        self.start_guide_session(exhibit.exhibit_id, source=source)
        if self.silent_on_speaking_entry:
            self.last_prompt_kind = 'guide_intro_silent'
            self.publish_dialog_state()
            return
        self.last_prompt_kind = 'guide_intro_accept'
        self.publish_dialog_state()
        if announce_accept:
            if not self.try_play_prerecorded_by_text(self.arrival_guide_accept_text, speech_kind='guide_intro_accept'):
                self.speak(self.arrival_guide_accept_text)
        self.run_gateway_request(
            self.build_intro_prompt(exhibit),
            fallback_prefix=self.api_key_missing_text,
            fallback_intro=exhibit.fallback_intro,
            prompt_kind='intro',
            context_exhibit_id=exhibit.exhibit_id,
            open_dialog_after_response=True,
        )

    def current_request_generation(self) -> int:
        with self.request_lock:
            return self.request_generation

    def request_generation_is_stale(self, generation: int) -> bool:
        return generation != self.current_request_generation()

    def interrupt_current_output(self, *, reason: str, preempt_request: bool = False) -> None:
        with self.tts_state_lock:
            was_busy = self.tts_busy or self.tts_busy_until > time.monotonic()
            self.tts_busy = False
            self.tts_busy_until = 0.0
            self.pending_post_tts_window_sec = 0.0
            self.pending_post_tts_dialog_exhibit_id = None
        self.ignore_asr_until = 0.0
        if preempt_request:
            with self.request_lock:
                self.request_generation += 1
                self.request_running = False
        control = String()
        control.data = 'stop'
        self.tts_control_pub.publish(control)
        if was_busy:
            self.publish_tts_busy(False)
        self.get_logger().info(
            f'interrupted current output: reason={reason}, preempt_request={preempt_request}'
        )

    def on_asr(self, msg: String) -> None:
        self.get_logger().info(f'ASR raw input: {msg.data!r}')
        device_state = str(self.current_device_state().get('state') or 'IDLE')
        if device_state == 'MOVING':
            self.get_logger().info(f'ignored ASR while device state is {device_state}')
            return
        if device_state == 'ARRIVED' and not self.pointing_window_is_active():
            self.get_logger().info('ignored ASR while waiting for ARRIVED UI confirmation')
            return
        if self.asr_should_be_ignored():
            self.get_logger().info('ignored ASR while TTS or gateway request is active')
            return
        incoming = self.clean_asr_text(msg.data, min_length=1)
        if not incoming:
            self.get_logger().info('ignored ASR after raw cleaning because text became empty')
            return
        woke, remainder = split_wake_prefix(incoming, self.wake_keywords)
        self.get_logger().info(
            f'ASR cleaned input: {incoming!r}, wake_window_active={self.wake_window_is_active()}, '
            f'dialog_window_active={self.dialog_window_is_active()}, '
            f'navigation_confirmation_active={self.navigation_confirmation_is_active()}, '
            f'guide_confirmation_active={self.guide_confirmation_is_active()}, '
            f'woke={woke}, remainder={remainder!r}'
        )
        if self.is_wake_ack_echo(incoming):
            self.get_logger().info('ignored ASR echo of wake acknowledgement')
            return
        if self.is_navigation_confirmation_echo(incoming):
            self.get_logger().info('ignored ASR echo of navigation confirmation prompt')
            return
        if self.is_guide_confirmation_echo(incoming):
            self.get_logger().info('ignored ASR echo of guide confirmation prompt')
            return
        if woke:
            if device_state in {'IDLE', 'SPEAKING'}:
                self.interrupt_current_output(reason='wake', preempt_request=True)
            self.get_logger().info(
                'wake keyword detected; acknowledging only and deferring any command to the next utterance'
            )
            self.last_prompt_kind = 'wake_ack'
            self.publish_dialog_state()
            self.acknowledge_wake()
            self.schedule_post_tts_window(self.wake_active_window_sec)
            return
        if device_state != 'SPEAKING' and not self.direct_input_is_active():
            self.get_logger().info('ignored ASR while sleeping and no direct-input window was active')
            return
        min_length = 1 if (self.navigation_confirmation_is_active() or self.guide_confirmation_is_active()) else 2
        question = self.clean_asr_text(incoming, min_length=min_length)
        if not question:
            self.get_logger().info(
                f'ignored ASR inside active dialog window because cleaned question was shorter than min_length={min_length}'
            )
            return
        self.get_logger().info(f'ASR follow-up accepted: {question!r}')
        trace_id = self.new_trace_id()
        self.publish_latency_event(
            trace_id,
            'command_received',
            source='asr',
            raw_text=incoming,
            question=question,
        )
        self.publish_latency_event(
            trace_id,
            'command_accepted',
            source='asr',
            question=question,
        )
        if device_state in {'IDLE', 'SPEAKING'}:
            self.interrupt_current_output(reason='accepted_asr', preempt_request=(device_state == 'SPEAKING'))
        self.handle_question(question, trace_id=trace_id, command_source='asr')

    def handle_question(
        self,
        question: str,
        *,
        trace_id: Optional[str] = None,
        command_source: str = 'unknown',
        streaming_enabled: Optional[bool] = None,
    ) -> None:
        self.get_logger().info(f'handling question: {question!r}')
        device_state = str(self.current_device_state().get('state') or 'IDLE')
        if self.handle_pending_navigation_confirmation(question):
            return
        if self.handle_pending_guide_confirmation(question):
            return
        if self.handle_dialog_exit(question):
            return
        if command_source == 'asr' and device_state == 'SPEAKING':
            exhibit = self.current_context_exhibit()
            if exhibit is None:
                self.get_logger().info('ignored ASR in SPEAKING because no exhibit context is active')
                return
            if not self.is_exhibit_relevant_question(question, exhibit):
                self.get_logger().info(f'ignored ASR question as irrelevant to current exhibit: {question!r}')
                self.last_prompt_kind = 'qa_relevance_rejected'
                self.publish_dialog_state()
                return
        elif self.handle_demo_intent(question):
            return
        if command_source == 'asr' and device_state != 'SPEAKING':
            pointed_exhibit = self.current_pointed_exhibit()
            if (
                pointed_exhibit is not None
                and self.should_start_intro_from_pointing(question, pointed_exhibit)
            ):
                self.get_logger().info(
                    f'pointing-followup intro accepted for {pointed_exhibit.exhibit_id}: {question!r}'
                )
                self.guide_completed_exhibit_ids.discard(pointed_exhibit.exhibit_id)
                self.set_current_exhibit_context(
                    pointed_exhibit.exhibit_id,
                    source='pointing_asr',
                )
                self.clear_pointed_exhibit(source='pointing_asr')
                self.arrival_interaction_declined_exhibit_id = None
                self.start_intro_for_exhibit(pointed_exhibit, source='pointing_asr')
                return
        exhibit = self.current_context_exhibit()
        if exhibit is None:
            self.get_logger().info('no current exhibit is active; replying with no-exhibit follow-up text')
            self.last_prompt_kind = 'no_exhibit'
            self.publish_dialog_state()
            text = self.no_exhibit_followup_text or self.no_exhibit_text
            if not self.try_play_prerecorded_by_text(text, speech_kind='no_exhibit'):
                self.speak(text)
            return
        if command_source == 'asr' and device_state == 'SPEAKING' and not self.is_exhibit_relevant_question(question, exhibit):
            self.get_logger().info(f'ignored ASR question as irrelevant to current exhibit: {question!r}')
            self.last_prompt_kind = 'qa_relevance_rejected'
            self.publish_dialog_state()
            return
        if self.try_play_curated_faq(question, exhibit, trace_id=trace_id):
            self.append_dialog_turn('user', question)
            return
        self.append_dialog_turn('user', question)
        prompt = self.build_qa_prompt(exhibit, question)
        if trace_id:
            self.publish_latency_event(
                trace_id,
                'prompt_ready',
                prompt_kind='qa',
                source=command_source,
                context_exhibit_id=exhibit.exhibit_id,
                question=question,
                prompt_chars=len(prompt),
                streaming_enabled=self.enable_streaming_response if streaming_enabled is None else streaming_enabled,
            )
        self.run_gateway_request(
            prompt,
            fallback_prefix='',
            fallback_intro=exhibit.fallback_intro,
            prompt_kind='qa',
            context_exhibit_id=exhibit.exhibit_id,
            open_dialog_after_response=True,
            trace_id=trace_id,
            streaming_enabled=streaming_enabled,
        )

    def wake_window_is_active(self) -> bool:
        with self.wake_state_lock:
            return time.monotonic() < self.wake_active_until

    def is_wake_ack_echo(self, text: str) -> bool:
        normalized = normalize_text(text)
        return any(
            normalize_text(ack) == normalized
            for ack in self.wake_ack_texts
            if normalize_text(ack)
        )

    def acknowledge_wake(self) -> None:
        ack = self.next_wake_ack_text()
        self.get_logger().info('wake acknowledged')
        if not self.try_play_prerecorded_by_text(ack, speech_kind='wake_ack'):
            self.speak(ack)

    def next_wake_ack_text(self) -> str:
        if not self.wake_ack_texts:
            return '我在。'
        index = self.wake_ack_index % len(self.wake_ack_texts)
        self.wake_ack_index += 1
        return self.wake_ack_texts[index]

    def handle_demo_intent(self, question: str) -> bool:
        context_exhibit_id = self.current_context_exhibit_id()
        if contains_pattern(question, self.capability_patterns):
            self.get_logger().info(f'capability intent matched for question={question!r}')
            self.last_prompt_kind = 'capability'
            if context_exhibit_id:
                self.schedule_post_tts_window(
                    self.dialog_active_window_sec,
                    dialog_exhibit_id=context_exhibit_id,
                )
            self.publish_dialog_state()
            if not self.try_play_prerecorded_by_text(self.capability_response_text, speech_kind='capability'):
                self.speak(self.capability_response_text)
            return True

        match_result = resolve_navigation_destination(
            question,
            self.navigation_request_patterns,
            self.navigation_alias_to_exhibit_id,
            minimum_candidate_score=self.navigation_minimum_candidate_score,
        )
        self.get_logger().info(
            'navigation intent resolution: '
            f'question={question!r}, is_navigation={match_result.is_navigation}, '
            f'destination={match_result.destination!r}, confidence={match_result.confidence:.3f}, '
            f'alias={match_result.matched_alias!r}, method={match_result.match_method}, '
            f'target_text={match_result.target_text!r}, normalized_target={match_result.normalized_target!r}, '
            f'pinyin_target={match_result.pinyin_target!r}, '
            f'best_candidate_alias={match_result.best_candidate_alias!r}, '
            f'best_candidate_destination={match_result.best_candidate_destination!r}, '
            f'best_text_score={match_result.best_candidate_text_score:.3f}, '
            f'best_pinyin_score={match_result.best_candidate_pinyin_score:.3f}, '
            f'best_blended_score={match_result.best_candidate_blended_score:.3f}, '
            f'best_candidate_score={match_result.best_candidate_score:.3f}, '
            f'acceptance_threshold={match_result.acceptance_threshold:.3f}'
        )
        if match_result.is_navigation:
            destination = match_result.destination
            if destination and match_result.confidence >= self.navigation_direct_match_threshold:
                self.get_logger().info(
                    f'navigation direct match accepted: destination={destination!r}, confidence={match_result.confidence:.3f}'
                )
                self.accept_navigation_request(destination, source='voice_navigation_direct')
                response = None
            elif destination and match_result.confidence >= self.navigation_confirm_match_threshold:
                self.get_logger().info(
                    f'navigation fuzzy confirmation required: destination={destination!r}, confidence={match_result.confidence:.3f}'
                )
                self.last_prompt_kind = 'navigation_confirm'
                response = self.start_navigation_confirmation(destination)
            else:
                self.get_logger().info(
                    'navigation request detected but no usable destination matched: '
                    f'target_text={match_result.target_text!r}, '
                    f'best_candidate_alias={match_result.best_candidate_alias!r}, '
                    f'best_candidate_destination={match_result.best_candidate_destination!r}, '
                    f'best_text_score={match_result.best_candidate_text_score:.3f}, '
                    f'best_pinyin_score={match_result.best_candidate_pinyin_score:.3f}, '
                    f'best_blended_score={match_result.best_candidate_blended_score:.3f}, '
                    f'best_candidate_score={match_result.best_candidate_score:.3f}, '
                    f'acceptance_threshold={match_result.acceptance_threshold:.3f}'
                )
                self.last_prompt_kind = 'navigation_unknown'
                if context_exhibit_id:
                    self.schedule_post_tts_window(
                        self.dialog_active_window_sec,
                        dialog_exhibit_id=context_exhibit_id,
                    )
                response = self.navigation_unknown_text
            self.publish_dialog_state()
            if response and not self.try_play_prerecorded_by_text(response, speech_kind=self.last_prompt_kind):
                self.speak(response)
            return True
        self.get_logger().info(f'question did not match built-in demo intents: {question!r}')
        return False

    def start_navigation_confirmation(self, exhibit_id: str) -> str:
        self.pending_navigation_confirmation = exhibit_id
        self.pending_navigation_confirmation_until = (
            time.monotonic() + max(self.navigation_confirmation_timeout_sec, 0.0)
        )
        exhibit = self.exhibits.get(exhibit_id)
        destination_name = exhibit.name if exhibit is not None else exhibit_id
        self.pending_navigation_confirmation_prompt = self.navigation_confirm_template.format(
            destination=destination_name
        )
        self.publish_dialog_state()
        return self.pending_navigation_confirmation_prompt

    def clear_navigation_confirmation(self) -> None:
        self.pending_navigation_confirmation = None
        self.pending_navigation_confirmation_until = 0.0
        self.pending_navigation_confirmation_prompt = ''
        self.publish_dialog_state()

    def navigation_confirmation_is_active(self) -> bool:
        return (
            self.pending_navigation_confirmation is not None
            and time.monotonic() < self.pending_navigation_confirmation_until
        )

    def start_guide_confirmation(self, exhibit_id: str) -> str:
        self.pending_guide_confirmation = exhibit_id
        self.pending_guide_confirmation_until = (
            time.monotonic() + max(self.guide_confirmation_timeout_sec, 0.0)
        )
        exhibit = self.exhibits.get(exhibit_id)
        destination_name = exhibit.name if exhibit is not None else exhibit_id
        self.pending_guide_confirmation_prompt = self.arrival_guide_confirm_template.format(
            destination=destination_name
        )
        self.publish_dialog_state()
        return self.pending_guide_confirmation_prompt

    def clear_guide_confirmation(self) -> None:
        self.pending_guide_confirmation = None
        self.pending_guide_confirmation_until = 0.0
        self.pending_guide_confirmation_prompt = ''
        self.publish_dialog_state()

    def guide_confirmation_is_active(self) -> bool:
        return (
            self.pending_guide_confirmation is not None
            and time.monotonic() < self.pending_guide_confirmation_until
        )

    def should_start_intro_from_pointing(self, question: str, exhibit: Exhibit) -> bool:
        if contains_pattern(question, self.pointing_intro_patterns):
            return True
        return self.is_exhibit_relevant_question(question, exhibit)

    def handle_dialog_exit(self, question: str) -> bool:
        if not self.current_context_exhibit_id() and not self.dialog_turn_history:
            return False
        if not contains_pattern(question, self.dialog_exit_patterns):
            return False
        current_exhibit_id = self.current_context_exhibit_id()
        if current_exhibit_id:
            self.guide_completed_exhibit_ids.add(current_exhibit_id)
        self.dialog_active_until = 0.0
        self.clear_dialog_history()
        self.end_guide_session(source='dialog_exit')
        self.last_prompt_kind = 'dialog_exit'
        self.publish_dialog_state()
        if not self.try_play_prerecorded_by_text(self.dialog_exit_text, speech_kind='dialog_exit'):
            self.speak(self.dialog_exit_text)
        return True

    def is_exhibit_relevant_question(self, question: str, exhibit: Exhibit) -> bool:
        normalized = normalize_text(question)
        if not normalized:
            return False
        alias_patterns = [
            alias for alias in exhibit.aliases
            if alias and alias != exhibit.exhibit_id
        ] + [exhibit.name]
        if contains_pattern(question, alias_patterns):
            return True
        if contains_pattern(question, self.qa_relevance_standalone_patterns):
            return True
        has_reference = contains_pattern(question, self.qa_relevance_reference_patterns)
        has_intent = contains_pattern(question, self.qa_relevance_intent_patterns)
        return has_reference and has_intent

    def handle_pending_guide_confirmation(self, question: str) -> bool:
        return False

    def handle_pending_navigation_confirmation(self, question: str) -> bool:
        if not self.navigation_confirmation_is_active():
            self.clear_navigation_confirmation()
            return False

        self.get_logger().info(
            f'handling pending navigation confirmation with question={question!r}, '
            f'pending_destination={self.pending_navigation_confirmation!r}'
        )

        if contains_pattern(question, self.navigation_confirm_no_patterns):
            self.clear_navigation_confirmation()
            self.last_prompt_kind = 'navigation_confirm_cancel'
            context_exhibit_id = self.current_context_exhibit_id()
            if context_exhibit_id:
                self.schedule_post_tts_window(
                    self.dialog_active_window_sec,
                    dialog_exhibit_id=context_exhibit_id,
                )
            self.publish_dialog_state()
            if not self.try_play_prerecorded_by_text(self.navigation_confirm_cancel_text, speech_kind='navigation_confirm_cancel'):
                self.speak(self.navigation_confirm_cancel_text)
            return True

        if contains_pattern(question, self.navigation_confirm_yes_patterns):
            exhibit_id = self.pending_navigation_confirmation
            self.clear_navigation_confirmation()
            if exhibit_id:
                return self.accept_navigation_request(exhibit_id, source='voice_navigation_confirm_yes')

        match_result = resolve_navigation_destination(
            question,
            self.navigation_request_patterns,
            self.navigation_alias_to_exhibit_id,
            minimum_candidate_score=self.navigation_minimum_candidate_score,
        )
        if not match_result.destination:
            match_result = resolve_destination_candidate_text(
                question,
                self.navigation_alias_to_exhibit_id,
                is_navigation=True,
                minimum_candidate_score=self.navigation_minimum_candidate_score,
            )
        self.get_logger().info(
            'navigation confirmation resolution: '
            f'question={question!r}, is_navigation={match_result.is_navigation}, '
            f'destination={match_result.destination!r}, confidence={match_result.confidence:.3f}, '
            f'alias={match_result.matched_alias!r}, method={match_result.match_method}, '
            f'target_text={match_result.target_text!r}, normalized_target={match_result.normalized_target!r}, '
            f'pinyin_target={match_result.pinyin_target!r}, '
            f'best_candidate_alias={match_result.best_candidate_alias!r}, '
            f'best_candidate_destination={match_result.best_candidate_destination!r}, '
            f'best_text_score={match_result.best_candidate_text_score:.3f}, '
            f'best_pinyin_score={match_result.best_candidate_pinyin_score:.3f}, '
            f'best_blended_score={match_result.best_candidate_blended_score:.3f}, '
            f'best_candidate_score={match_result.best_candidate_score:.3f}, '
            f'acceptance_threshold={match_result.acceptance_threshold:.3f}'
        )
        if match_result.is_navigation and match_result.destination:
            self.clear_navigation_confirmation()
            if match_result.confidence >= self.navigation_direct_match_threshold:
                self.accept_navigation_request(match_result.destination, source='voice_navigation_confirm_resolved')
            elif match_result.confidence >= self.navigation_confirm_match_threshold:
                self.last_prompt_kind = 'navigation_confirm'
                prompt = self.start_navigation_confirmation(match_result.destination)
                if not self.try_play_prerecorded_by_text(prompt, speech_kind='navigation_confirm'):
                    self.speak(prompt)
            else:
                self.last_prompt_kind = 'navigation_unknown'
                self.publish_dialog_state()
                if not self.try_play_prerecorded_by_text(self.navigation_unknown_text, speech_kind='navigation_unknown'):
                    self.speak(self.navigation_unknown_text)
            return True

        self.last_prompt_kind = 'navigation_confirm_reprompt'
        context_exhibit_id = self.current_context_exhibit_id()
        if context_exhibit_id:
            self.schedule_post_tts_window(
                self.dialog_active_window_sec,
                dialog_exhibit_id=context_exhibit_id,
            )
        self.publish_dialog_state()
        if not self.try_play_prerecorded_by_text(self.navigation_confirm_reprompt_text, speech_kind='navigation_confirm_reprompt'):
            self.speak(self.navigation_confirm_reprompt_text)
        return True

    def is_navigation_confirmation_echo(self, text: str) -> bool:
        if not self.pending_navigation_confirmation_prompt:
            return False
        return normalize_text(text) == normalize_text(self.pending_navigation_confirmation_prompt)

    def is_guide_confirmation_echo(self, text: str) -> bool:
        if not self.pending_guide_confirmation_prompt:
            return False
        return normalize_text(text) == normalize_text(self.pending_guide_confirmation_prompt)

    @staticmethod
    def clean_asr_text(text: str, min_length: int = 2) -> str:
        cleaned = text.strip().strip('，。,.!?！？ ')
        if len(cleaned) < min_length:
            return ''
        return cleaned

    def build_intro_prompt(self, exhibit: Exhibit) -> str:
        return (
            '你是智慧文博博物馆导览机器人。请根据展品资料，为现场观众讲解当前展品。\n'
            '要求：中文回答，适合语音播报，亲切、生动、准确，必须用一句完整的话讲清楚，不要分成两句或列点，控制在45到80字。\n'
            f'{self.tts_style_rules(exhibit)}\n'
            f'当前展品：{exhibit.name}\n\n'
            f'展品资料：\n{exhibit.context}'
        )

    def build_qa_prompt(self, exhibit: Exhibit, question: str) -> str:
        history_lines = []
        for turn in self.dialog_turn_history:
            speaker = '游客' if turn['role'] == 'user' else '机器人'
            history_lines.append(f'{speaker}：{turn["content"]}')
        history_block = '\n'.join(history_lines[-self.dialog_history_turn_limit * 2:]) or '无'
        context_source = '导航目标展品' if self.navigation_target_exhibit_id == exhibit.exhibit_id else '当前展品'
        return (
            '你是智慧文博博物馆导览机器人。请只根据给定展品资料回答游客问题。\n'
            '如果资料不足，请诚实说明，并基于已有资料给出最接近的解释。\n'
            '要求：中文回答，适合语音播报，必须用一句完整的话直接讲清楚，不要分成两句或列点，控制在35到70字。\n'
            f'{self.tts_style_rules(exhibit)}\n'
            f'对话上下文：{context_source}\n\n'
            f'当前展品：{exhibit.name}\n\n'
            f'展品资料：\n{exhibit.context}\n\n'
            f'最近对话：\n{history_block}\n\n'
            f'游客问题：{question}'
        )

    def try_play_curated_faq(self, question: str, exhibit: Exhibit, *, trace_id: Optional[str]) -> bool:
        if self.prerecorded_catalog is None:
            return False
        normalized_question = normalize_text(question)
        for response in self.prerecorded_catalog.responses_for_exhibit(exhibit.exhibit_id):
            if response.faq_intent is None:
                continue
            if any(normalize_text(pattern) in normalized_question for pattern in response.patterns):
                if trace_id:
                    self.publish_latency_event(
                        trace_id,
                        'prerecorded_faq_match',
                        response_id=response.response_id,
                        faq_intent=response.faq_intent,
                        exhibit_id=exhibit.exhibit_id,
                    )
                return self.play_prerecorded_response(response, trace_id=trace_id)
        return False

    def try_play_prerecorded_by_text(
        self,
        text: str,
        *,
        speech_kind: str,
        trace_id: Optional[str] = None,
    ) -> bool:
        if not self.prerecorded_enabled or self.prerecorded_catalog is None:
            return False
        normalized = text.strip()
        for response in self.prerecorded_catalog.responses:
            if response.source_text == normalized and response.speech_kind == speech_kind:
                self.play_prerecorded_response(response, trace_id=trace_id)
                return True
        return False

    def play_prerecorded_response_by_id(
        self,
        response_id: str,
        *,
        trace_id: Optional[str],
        allow_tts_fallback: bool = True,
    ) -> bool:
        if self.prerecorded_catalog is None:
            return False
        response = self.prerecorded_catalog.get(response_id)
        if response is None:
            return False
        return self.play_prerecorded_response(
            response,
            trace_id=trace_id,
            allow_tts_fallback=allow_tts_fallback,
        )

    def prerecorded_busy_seconds(self, response: PreRecordedResponse) -> float:
        return (response.duration_ms / 1000.0) + self.asr_resume_margin_sec

    def play_prerecorded_response(
        self,
        response: PreRecordedResponse,
        *,
        trace_id: Optional[str],
        allow_tts_fallback: bool = True,
    ) -> bool:
        if not self.prerecorded_enabled or self.prerecorded_catalog is None:
            return False
        if not response.audio_path.exists():
            if allow_tts_fallback and self.prerecorded_fallback_to_tts and response.fallback_text:
                self.get_logger().warn(
                    f'prerecorded asset missing for {response.response_id}; falling back to TTS'
                )
                self.speak_with_trace(response.fallback_text, trace_id=trace_id, speech_kind=response.speech_kind)
                return True
            return False
        busy_duration_s = self.prerecorded_busy_seconds(response)
        self.ignore_asr_until = max(self.ignore_asr_until, time.monotonic() + busy_duration_s)
        self.mark_tts_busy(busy_duration_s)
        trace_id = trace_id or self.new_trace_id()
        self.publish_latency_event(
            trace_id,
            'prerecorded_busy_set',
            response_id=response.response_id,
            catalog_duration_ms=response.duration_ms,
            busy_duration_ms=int(round(busy_duration_s * 1000.0)),
            busy_source='catalog_duration_ms',
        )
        self.publish_latency_event(
            trace_id,
            'first_prerecorded_publish',
            response_id=response.response_id,
            speech_kind=response.speech_kind,
        )
        msg = String()
        msg.data = json.dumps(
            {
                'trace_id': trace_id,
                'response_id': response.response_id,
                'audio_path': str(response.audio_path),
                'speech_kind': response.speech_kind,
            },
            ensure_ascii=False,
            sort_keys=True,
        )
        self.prerecorded_pub.publish(msg)
        self.get_logger().info(f'published prerecorded response: {response.response_id}')
        return True

    def run_gateway_request(
        self,
        prompt: str,
        fallback_prefix: str,
        fallback_intro: str,
        *,
        prompt_kind: str,
        context_exhibit_id: Optional[str],
        open_dialog_after_response: bool,
        trace_id: Optional[str] = None,
        streaming_enabled: Optional[bool] = None,
    ) -> None:
        with self.request_lock:
            self.request_generation += 1
            request_generation = self.request_generation
            self.request_running = True

        self.last_prompt_kind = prompt_kind
        self.publish_dialog_state()

        worker = threading.Thread(
            target=self.complete_and_speak,
            args=(
                prompt,
                fallback_prefix,
                fallback_intro,
                prompt_kind,
                context_exhibit_id,
                open_dialog_after_response,
                trace_id,
                self.enable_streaming_response if streaming_enabled is None else streaming_enabled,
                request_generation,
            ),
            daemon=True,
        )
        worker.start()

    def complete_and_speak(
        self,
        prompt: str,
        fallback_prefix: str,
        fallback_intro: str,
        prompt_kind: str,
        context_exhibit_id: Optional[str],
        open_dialog_after_response: bool,
        trace_id: Optional[str],
        streaming_enabled: bool,
        request_generation: int,
    ) -> None:
        try:
            if self.client is None:
                fallback = self.join_speech(fallback_prefix, fallback_intro)
                if self.request_generation_is_stale(request_generation):
                    return
                if context_exhibit_id:
                    self.append_dialog_turn('assistant', fallback)
                if open_dialog_after_response and context_exhibit_id:
                    self.schedule_post_tts_window(
                        self.dialog_active_window_sec,
                        dialog_exhibit_id=context_exhibit_id,
                    )
                self.speak_with_trace(fallback, trace_id=trace_id, speech_kind=prompt_kind)
                return
            answer, streamed_output = self.call_gateway(
                prompt,
                trace_id=trace_id,
                streaming_enabled=streaming_enabled,
                speech_kind=prompt_kind,
                request_generation=request_generation,
            )
            if self.request_generation_is_stale(request_generation):
                return
            if answer:
                if context_exhibit_id:
                    self.append_dialog_turn('assistant', answer)
                if open_dialog_after_response and context_exhibit_id:
                    self.schedule_post_tts_window(
                        self.dialog_active_window_sec,
                        dialog_exhibit_id=context_exhibit_id,
                    )
                if not streamed_output:
                    self.speak_with_trace(answer, trace_id=trace_id, speech_kind=prompt_kind)
                return
            fallback = self.join_speech(self.gateway_error_text, fallback_intro)
            if self.request_generation_is_stale(request_generation):
                return
            if context_exhibit_id:
                self.append_dialog_turn('assistant', fallback)
            if open_dialog_after_response and context_exhibit_id:
                self.schedule_post_tts_window(
                    self.dialog_active_window_sec,
                    dialog_exhibit_id=context_exhibit_id,
                )
            self.speak_with_trace(fallback, trace_id=trace_id, speech_kind=prompt_kind)
        finally:
            with self.request_lock:
                if request_generation == self.request_generation:
                    self.request_running = False
            if trace_id:
                self.first_tts_publish_trace_ids.discard(trace_id)
            self.last_prompt_kind = f'{prompt_kind}_complete'
            self.publish_dialog_state()

    def call_gateway(
        self,
        prompt: str,
        *,
        trace_id: Optional[str] = None,
        streaming_enabled: bool = False,
        speech_kind: str = 'generic',
        request_generation: Optional[int] = None,
    ) -> tuple[str, bool]:
        if self.client is None:
            return '', False
        messages = [
            {'role': 'system', 'content': '你是一名严谨、亲切的中文博物馆讲解员。'},
            {'role': 'user', 'content': prompt},
        ]
        if trace_id:
            self.publish_latency_event(
                trace_id,
                'request_started',
                streaming_enabled=streaming_enabled,
                prompt_chars=len(prompt),
            )
        try:
            if streaming_enabled:
                return self.call_gateway_streaming(
                    messages,
                    trace_id=trace_id,
                    speech_kind=speech_kind,
                    request_generation=request_generation,
                )
            completion = self.client.chat.completions.create(
                model=self.model,
                messages=messages,
                temperature=self.temperature,
                extra_body={'enable_thinking': self.enable_thinking},
            )
            content = completion.choices[0].message.content
            answer = self.limit_response(str(content or '').strip())
            if trace_id:
                self.publish_latency_event(
                    trace_id,
                    'full_response_received',
                    response_chars=len(answer),
                )
            return answer, False
        except Exception as exc:
            self.get_logger().error(f'gateway request failed: {exc}')
            if trace_id:
                self.publish_latency_event(trace_id, 'request_failed', error=str(exc))
            return '', False

    def call_gateway_streaming(
        self,
        messages: list[dict],
        *,
        trace_id: Optional[str],
        speech_kind: str,
        request_generation: Optional[int],
    ) -> tuple[str, bool]:
        completion = self.client.chat.completions.create(
            model=self.model,
            messages=messages,
            temperature=self.temperature,
            extra_body={'enable_thinking': self.enable_thinking},
            stream=True,
            stream_options={'include_usage': True},
        )
        response_parts: list[str] = []
        pending_text = ''
        first_chunk_seen = False
        for chunk in completion:
            if request_generation is not None and self.request_generation_is_stale(request_generation):
                break
            if not getattr(chunk, 'choices', None):
                usage = getattr(chunk, 'usage', None)
                if trace_id and usage is not None:
                    self.publish_latency_event(
                        trace_id,
                        'stream_usage',
                        prompt_tokens=getattr(usage, 'prompt_tokens', None),
                        completion_tokens=getattr(usage, 'completion_tokens', None),
                        total_tokens=getattr(usage, 'total_tokens', None),
                    )
                continue
            delta = chunk.choices[0].delta.content or ''
            if not delta:
                continue
            if trace_id and not first_chunk_seen:
                first_chunk_seen = True
                self.publish_latency_event(trace_id, 'first_stream_chunk', chunk_chars=len(delta))
            response_parts.append(delta)
            pending_text += delta
            flush_segments, pending_text = self.split_completed_stream_segments(pending_text)
            if flush_segments:
                self.publish_streaming_segments(flush_segments, trace_id=trace_id, speech_kind=speech_kind)
        if request_generation is not None and self.request_generation_is_stale(request_generation):
            return ''.join(response_parts).strip(), True
        if pending_text.strip():
            self.publish_streaming_segments(
                self.split_tts_segments(pending_text),
                trace_id=trace_id,
                speech_kind=speech_kind,
            )
        answer = self.limit_response(''.join(response_parts).strip())
        if trace_id:
            self.publish_latency_event(
                trace_id,
                'stream_completed',
                response_chars=len(answer),
            )
        return answer, True

    def limit_response(self, text: str) -> str:
        if len(text) <= self.max_response_chars:
            return text
        return text[:self.max_response_chars].rstrip('，。,. ') + '。'

    @staticmethod
    def join_speech(prefix: str, body: str) -> str:
        parts = [part.strip() for part in [prefix, body] if part.strip()]
        return ''.join(parts)

    def speak_with_trace(self, text: str, *, trace_id: Optional[str], speech_kind: str = 'generic') -> None:
        previous_trace_id = self.active_tts_trace_id
        previous_speech_kind = self.active_tts_speech_kind
        self.active_tts_trace_id = trace_id
        self.active_tts_speech_kind = speech_kind
        try:
            self.speak(text)
        finally:
            self.active_tts_trace_id = previous_trace_id
            self.active_tts_speech_kind = previous_speech_kind

    def publish_streaming_segments(
        self,
        segments: list[str],
        *,
        trace_id: Optional[str],
        speech_kind: str,
    ) -> None:
        segments = [self.normalize_tts_text(segment) for segment in segments]
        segments = [segment for segment in segments if segment]
        self._publish_tts_segments(
            segments,
            trace_id=trace_id,
            speech_kind=speech_kind,
            sleep_between=False,
        )

    def _publish_tts_segments(
        self,
        segments: list[str],
        *,
        trace_id: Optional[str],
        speech_kind: str,
        sleep_between: bool,
    ) -> None:
        if not segments:
            return
        duration = self.extend_asr_ignore_window(segments)
        self.mark_tts_busy(duration)
        for index, segment in enumerate(segments):
            if trace_id and trace_id not in self.first_tts_publish_trace_ids:
                self.first_tts_publish_trace_ids.add(trace_id)
                self.publish_latency_event(
                    trace_id,
                    'first_tts_publish',
                    segment_chars=len(segment),
                    speech_kind=speech_kind,
                )
            if trace_id:
                self.publish_tts_trace(
                    trace_id,
                    segment_index=index,
                    segment_count=len(segments),
                    text=segment,
                    speech_kind=speech_kind,
                )
            msg = String()
            msg.data = segment
            self.tts_pub.publish(msg)
            self.get_logger().info(
                f'published TTS segment {index + 1}/{len(segments)}: {msg.data[:80]}'
            )
            if sleep_between and index + 1 < len(segments):
                time.sleep(self.segment_wait_seconds(segment))

    def speak(self, text: str) -> None:
        text = self.normalize_tts_text(text)
        segments = self.split_tts_segments(text)
        self._publish_tts_segments(
            segments,
            trace_id=self.active_tts_trace_id,
            speech_kind=self.active_tts_speech_kind,
            sleep_between=True,
        )

    def split_completed_stream_segments(self, text: str) -> tuple[list[str], str]:
        normalized = re.sub(r'\s+', ' ', text.strip())
        if not normalized:
            return [], ''
        completed_sentences = re.findall(r'[^。！？!?]+[。！？!?]', normalized)
        if not completed_sentences:
            return [], normalized
        consumed = ''.join(completed_sentences)
        remainder = normalized[len(consumed):].lstrip()
        if len(consumed) < self.min_streaming_segment_chars and len(normalized) < self.max_tts_segment_chars:
            return [], normalized
        return self.split_tts_segments(consumed), remainder

    def split_tts_segments(self, text: str) -> list[str]:
        normalized = re.sub(r'\s+', ' ', text.strip())
        if not normalized:
            return []
        sentences = re.findall(r'[^。！？!?]+[。！？!?]?', normalized)
        segments = []
        current = ''
        for sentence in sentences or [normalized]:
            sentence = sentence.strip()
            if not sentence:
                continue
            if len(sentence) > self.max_tts_segment_chars:
                if current:
                    segments.append(current)
                    current = ''
                segments.extend(self.split_long_sentence(sentence))
                continue
            if current and len(current) + len(sentence) > self.max_tts_segment_chars:
                segments.append(current)
                current = sentence
            else:
                current += sentence
        if current:
            segments.append(current)
        return segments

    def split_long_sentence(self, sentence: str) -> list[str]:
        pieces = re.findall(r'[^，,、；;]+[，,、；;]?', sentence)
        segments = []
        current = ''
        for piece in pieces or [sentence]:
            piece = piece.strip()
            if not piece:
                continue
            if len(piece) > self.max_tts_segment_chars:
                if current:
                    segments.append(current)
                    current = ''
                segments.extend(
                    piece[start:start + self.max_tts_segment_chars]
                    for start in range(0, len(piece), self.max_tts_segment_chars)
                )
                continue
            if current and len(current) + len(piece) > self.max_tts_segment_chars:
                segments.append(current)
                current = piece
            else:
                current += piece
        if current:
            segments.append(current)
        return segments

    @staticmethod
    def int_to_chinese(value: int) -> str:
        digits = '零一二三四五六七八九'
        units = ['', '十', '百', '千']
        if value == 0:
            return '零'
        if value >= 10000:
            high = MuseumGuide.int_to_chinese(value // 10000)
            low = value % 10000
            if low == 0:
                return high + '万'
            return high + '万' + MuseumGuide.int_to_chinese(low).lstrip('零')
        chars = []
        zero_pending = False
        text = str(value)
        length = len(text)
        for index, char in enumerate(text):
            digit = int(char)
            unit_index = length - index - 1
            if digit == 0:
                zero_pending = bool(chars)
                continue
            if zero_pending:
                chars.append('零')
                zero_pending = False
            chars.append(digits[digit] + units[unit_index])
        result = ''.join(chars)
        if result.startswith('一十'):
            result = result[1:]
        return result

    @staticmethod
    def digits_to_chinese_digits(text: str) -> str:
        digits = '零一二三四五六七八九'
        return ''.join(digits[int(char)] for char in text)

    @classmethod
    def number_to_chinese(cls, text: str, suffix: str = '') -> str:
        if suffix == '年' and text.isdigit() and len(text) in {3, 4}:
            return cls.digits_to_chinese_digits(text)
        if '.' in text:
            integer_text, decimal_text = text.split('.', 1)
            integer_part = cls.int_to_chinese(int(integer_text or '0'))
            decimal_part = cls.digits_to_chinese_digits(decimal_text)
            return f'{integer_part}点{decimal_part}'
        return cls.int_to_chinese(int(text))

    @classmethod
    def normalize_tts_text(cls, text: str) -> str:
        normalized = text.strip()
        if not normalized:
            return ''
        unit_replacements = {
            'cm': '厘米',
            'CM': '厘米',
            'kg': '千克',
            'KG': '千克',
            'g': '克',
            'G': '克',
            'm': '米',
            'M': '米',
        }
        for raw, replacement in unit_replacements.items():
            normalized = re.sub(rf'(?<=\d)\s*{raw}\b', replacement, normalized)

        def convert(match: re.Match) -> str:
            number = match.group(1)
            suffix = match.group(2) or ''
            return cls.number_to_chinese(number, suffix=suffix) + suffix

        return re.sub(r'(\d+(?:\.\d+)?)(年?)', convert, normalized)

    def segment_wait_seconds(self, segment: str) -> float:
        speech_rate = max(self.tts_chars_per_second, 1.0)
        return self.tts_segment_pause_sec + len(segment) / speech_rate

    def extend_asr_ignore_window(self, segments: list[str]) -> float:
        duration = sum(self.segment_wait_seconds(segment) for segment in segments)
        self.ignore_asr_until = max(
            self.ignore_asr_until,
            time.monotonic() + duration + self.asr_resume_margin_sec,
        )
        return duration + self.asr_resume_margin_sec

    def mark_tts_busy(self, duration: float) -> None:
        if duration <= 0:
            return
        busy_until = time.monotonic() + duration
        with self.tts_state_lock:
            self.tts_busy_until = max(self.tts_busy_until, busy_until)
            should_publish = not self.tts_busy
            self.tts_busy = True
        if should_publish:
            self.publish_tts_busy(True)
        threading.Thread(
            target=self.clear_tts_busy_after,
            args=(busy_until,),
            daemon=True,
        ).start()

    def clear_tts_busy_after(self, busy_until: float) -> None:
        delay = max(0.0, busy_until - time.monotonic())
        time.sleep(delay)
        post_tts_window_sec = 0.0
        post_tts_dialog_exhibit_id = None
        with self.tts_state_lock:
            if time.monotonic() + 0.01 < self.tts_busy_until:
                return
            self.tts_busy = False
            post_tts_window_sec = self.pending_post_tts_window_sec
            post_tts_dialog_exhibit_id = self.pending_post_tts_dialog_exhibit_id
            self.pending_post_tts_window_sec = 0.0
            self.pending_post_tts_dialog_exhibit_id = None
        self.publish_tts_busy(False)
        if post_tts_dialog_exhibit_id is not None:
            self.get_logger().info(
                f'opening dialog window for exhibit {post_tts_dialog_exhibit_id} after TTS completed'
            )
            self.open_dialog_window(post_tts_dialog_exhibit_id, post_tts_window_sec)
            return
        if post_tts_window_sec > 0.0:
            self.get_logger().info('opening wake window after TTS completed')
            self.enter_direct_window(post_tts_window_sec)

    def publish_tts_busy(self, busy: bool) -> None:
        msg = Bool()
        msg.data = busy
        self.tts_busy_pub.publish(msg)
        self.get_logger().info(f'tts_busy={busy}')
        self.publish_dialog_state()

    def asr_should_be_ignored(self) -> bool:
        if self.direct_input_is_active():
            return False
        device_state = str(self.current_device_state().get('state') or 'IDLE')
        if device_state in {'IDLE', 'SPEAKING'}:
            return False
        if self.request_running:
            return True
        now = time.monotonic()
        return now < self.ignore_asr_until or now < self.tts_busy_until


def main(args=None):
    rclpy.init(args=args)
    node = MuseumGuide()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
