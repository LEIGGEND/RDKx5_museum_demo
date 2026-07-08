import argparse
import ast
import contextlib
import json
import os
import re
import shlex
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk
from collections import deque

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import Float32 as RosFloat32
    from std_msgs.msg import String as RosString
except Exception:
    rclpy = None
    SingleThreadedExecutor = None
    Node = None
    RosFloat32 = None
    RosString = None

from robot_touch_panel.chassis_control import (
    BAUDRATE,
    DEFAULT_PORTS,
    ChassisSerial,
    DriveState,
    ProcessHandle,
    scale_rgb,
)
from robot_touch_panel.navigation_bridge import (
    build_guide_exhibit_shortcuts,
    load_guide_exhibit_choices,
    parse_topic_echo_string,
    summarize_navigation_status,
)


BG = '#0d1321'
PANEL = '#162033'
CARD = '#1f2a44'
CARD_ACTIVE = '#2d6cdf'
TEXT = '#f7f9fc'
MUTED = '#9fb0cc'
ACCENT = '#35d0ba'
DANGER = '#f25f5c'
WARNING = '#ffbd4a'

FONT_TITLE = ('DejaVu Sans', 22, 'bold')
FONT_SUBTITLE = ('DejaVu Sans', 12)
FONT_CARD = ('DejaVu Sans', 15, 'bold')
FONT_BUTTON = ('DejaVu Sans', 12, 'bold')
FONT_SMALL = ('DejaVu Sans', 10)
BUTTON_WRAP_PADDING_PX = 18
LABEL_WRAP_PADDING_PX = 24
NAVIGATION_TARGET_PLACEHOLDER = '选择展品 1 / 2 / 3'
NAVIGATION_TARGET_STYLE = 'Panel.TCombobox'
TTS_NODE_NAME = '/matcha_tts'
TTS_NODE_STARTUP_TIMEOUT_SEC = 35.0
BATTERY_VOLTAGE_TOPIC = '/bat_vol'
BATTERY_FULL_VOLTAGE = 12.6
BATTERY_LOW_VOLTAGE = 11.19
BATTERY_VERY_LOW_VOLTAGE = 10.86
BATTERY_CRITICAL_VOLTAGE = 10.50
BATTERY_OVERVOLTAGE = 12.75
BATTERY_HYSTERESIS_VOLTAGE = 0.05
BATTERY_REFRESH_MS = 1000
BATTERY_STALE_SEC = 8.0
BATTERY_ALERT_REPEAT_SEC = 60.0
BATTERY_BRIDGE_RESTART_SEC = 12.0
BATTERY_SHELL_PROBE_TIMEOUT_SEC = 6.0
BATTERY_HISTORY_LIMIT = 300
BATTERY_HISTORY_SPAN_SEC = 300.0

DEBUG_STATUS_TOPIC = '/museum_debug/status'
DEBUG_STATUS_STALE_SEC = 4.0

# Singleton guard for ``museum_navigation_manager`` on the touch panel.
#
# The touch panel derives a per-session unique ROS node name from its own
# process id (``museum_navigation_manager_<panel_pid>``) and passes it to the
# launch file as the ``node_name`` argument. Before starting a new manager,
# the panel ``pkill``s any leftover process whose command line advertises a
# ``museum_navigation_manager``-prefixed node name. This gives us a code-level
# singleton per touch panel session: even if an old process survived, the new
# one will use a distinct ROS node name and cannot collide in the ROS graph.
NAVIGATION_MANAGER_NODE_PREFIX = 'museum_navigation_manager'
NAVIGATION_MANAGER_CLEANUP_TIMEOUT_SEC = 4.0
NAVIGATION_STATUS_TOPIC = '/museum_navigation/status_summary'
NAVIGATION_GOAL_TOPIC = '/museum_navigation/go_to_exhibit'
NAVIGATION_STATUS_STALE_SEC = 5.0
DEVICE_STATE_TOPIC = '/museum_guide/device_state'
START_SPEAKING_TOPIC = '/museum_guide/start_speaking'
DEVICE_STATE_STALE_SEC = 5.0

LIGHT_MODES = {
    1: '单色',
    2: '呼吸',
    3: '彩色',
    4: '警灯',
    5: '眼睛',
    6: '跑马灯',
}

COLOR_PRESETS = (
    ('白色', (255, 255, 255)),
    ('红色', (255, 0, 0)),
    ('绿色', (0, 255, 0)),
    ('蓝色', (0, 0, 255)),
    ('青色', (0, 255, 255)),
    ('紫色', (255, 0, 255)),
    ('黄色', (255, 255, 0)),
    ('暖白', (255, 180, 80)),
)


def classify_battery_voltage(voltage: float | None, previous_level: str = 'unknown') -> dict[str, object]:
    if voltage is None:
        return {
            'level': 'unknown',
            'label': '电池: 等待 /bat_vol',
            'detail': '电池电压: 等待底盘驱动发布 /bat_vol',
            'alert': '未检测到电池电压话题',
            'percentage_range': '--',
            'color': MUTED,
            'needs_alert': False,
        }

    voltage_value = float(voltage)
    if voltage_value > BATTERY_OVERVOLTAGE:
        return {
            'level': 'overvoltage',
            'label': f'电池: {voltage_value:.2f} V / 异常',
            'detail': f'电池电压: {voltage_value:.2f} V · 超出满电上限',
            'alert': '电池电压高于 12.75V，请检查电源或采样是否异常。',
            'percentage_range': '异常',
            'color': WARNING,
            'needs_alert': True,
        }

    if previous_level == 'critical' and voltage_value < (BATTERY_CRITICAL_VOLTAGE + BATTERY_HYSTERESIS_VOLTAGE):
        voltage_value = BATTERY_CRITICAL_VOLTAGE - 0.01
    elif previous_level == 'very_low' and voltage_value < (BATTERY_VERY_LOW_VOLTAGE + BATTERY_HYSTERESIS_VOLTAGE):
        voltage_value = BATTERY_VERY_LOW_VOLTAGE - 0.01
    elif previous_level == 'low' and voltage_value < (BATTERY_LOW_VOLTAGE + BATTERY_HYSTERESIS_VOLTAGE):
        voltage_value = BATTERY_LOW_VOLTAGE - 0.01

    if voltage_value < BATTERY_CRITICAL_VOLTAGE:
        return {
            'level': 'critical',
            'label': f'电池: {voltage_value:.2f} V / 0~10%',
            'detail': f'电池电压: {voltage_value:.2f} V · 0~10% · 低电量保护',
            'alert': '低电量保护：电池低于 10.50V，机器人可能停止运行，请立即充电。',
            'percentage_range': '0~10%',
            'color': DANGER,
            'needs_alert': True,
        }
    if voltage_value < BATTERY_VERY_LOW_VOLTAGE:
        return {
            'level': 'very_low',
            'label': f'电池: {voltage_value:.2f} V / 10~20%',
            'detail': f'电池电压: {voltage_value:.2f} V · 10~20% · 建议立即充电',
            'alert': '电池电量低于 20%，建议尽快充电。',
            'percentage_range': '10~20%',
            'color': DANGER,
            'needs_alert': True,
        }
    if voltage_value < BATTERY_LOW_VOLTAGE:
        return {
            'level': 'low',
            'label': f'电池: {voltage_value:.2f} V / 20~40%',
            'detail': f'电池电压: {voltage_value:.2f} V · 20~40% · 请安排充电',
            'alert': '电池电量低于 40%，请及时充电。',
            'percentage_range': '20~40%',
            'color': WARNING,
            'needs_alert': True,
        }
    return {
        'level': 'normal',
        'label': f'电池: {voltage_value:.2f} V / 40~100%',
        'detail': f'电池电压: {voltage_value:.2f} V · 40~100% · 电量充足',
        'alert': '电池状态正常',
        'percentage_range': '40~100%',
        'color': ACCENT,
        'needs_alert': False,
    }


def parse_battery_voltage_echo(output: str) -> float | None:
    match = re.search(r'([-+]?\d+(?:\.\d+)?)', output)
    if not match:
        return None
    try:
        return float(match.group(1))
    except ValueError:
        return None


class BatteryVoltageBridge:
    def __init__(self, *, node_name: str, topic_name: str = BATTERY_VOLTAGE_TOPIC):
        self.node_name = node_name
        self.topic_name = topic_name
        self._lock = threading.Lock()
        self._executor = None
        self._node = None
        self._thread = None
        self._owns_rclpy = False
        self._running = False
        self._latest_voltage = None
        self._latest_voltage_at = 0.0
        self._history = deque(maxlen=BATTERY_HISTORY_LIMIT)
        self.last_error = ''

    def start(self) -> None:
        if rclpy is None or Node is None or SingleThreadedExecutor is None or RosFloat32 is None:
            self.last_error = 'rclpy is unavailable'
            return
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                self._owns_rclpy = True
            self._node = Node(self.node_name)
            self._node.create_subscription(RosFloat32, self.topic_name, self._on_voltage, 10)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._running = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self.last_error = str(exc)
            self._running = False
            with contextlib.suppress(Exception):
                if self._node is not None:
                    self._node.destroy_node()
            self._node = None
            if self._owns_rclpy and rclpy is not None and rclpy.ok():
                with contextlib.suppress(Exception):
                    rclpy.shutdown()
                self._owns_rclpy = False

    def _spin(self) -> None:
        while self._running and self._executor is not None:
            try:
                self._executor.spin_once(timeout_sec=0.2)
            except Exception as exc:
                self.last_error = str(exc)
                self._running = False
                break

    def _on_voltage(self, msg) -> None:
        with self._lock:
            value = float(msg.data)
            now = time.monotonic()
            self._latest_voltage = value
            self._latest_voltage_at = now
            self._history.append((now, value))

    def latest_voltage(self, *, max_age_sec: float | None = None) -> float | None:
        with self._lock:
            if not self._running and self.last_error:
                self._restart_locked()
            voltage = self._latest_voltage
            voltage_at = self._latest_voltage_at
        if voltage is None:
            return None
        if max_age_sec is not None and voltage_at > 0.0 and (time.monotonic() - voltage_at) > max_age_sec:
            return None
        return voltage

    def recent_history(self, *, max_age_sec: float = BATTERY_HISTORY_SPAN_SEC) -> list[tuple[float, float]]:
        with self._lock:
            history = list(self._history)
        if max_age_sec <= 0:
            return history
        now = time.monotonic()
        return [entry for entry in history if (now - entry[0]) <= max_age_sec]

    def restart(self) -> bool:
        with self._lock:
            return self._restart_locked()

    def _restart_locked(self) -> bool:
        self._running = False
        old_thread = self._thread
        self._thread = None
        if old_thread is not None:
            with contextlib.suppress(Exception):
                old_thread.join(timeout=1.0)
        if self._executor is not None and self._node is not None:
            with contextlib.suppress(Exception):
                self._executor.remove_node(self._node)
        if self._node is not None:
            with contextlib.suppress(Exception):
                self._node.destroy_node()
        self._executor = None
        self._node = None
        if rclpy is None or Node is None or SingleThreadedExecutor is None or RosFloat32 is None:
            self.last_error = 'rclpy is unavailable'
            return False
        try:
            self._node = Node(self.node_name)
            self._node.create_subscription(RosFloat32, self.topic_name, self._on_voltage, 10)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._running = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self.last_error = str(exc)
            self._running = False
            with contextlib.suppress(Exception):
                if self._node is not None:
                    self._node.destroy_node()
            self._node = None
            return False
        self.last_error = ''
        return True

    def publisher_count(self, topic_name: str) -> int:
        if self._node is None:
            return 0
        try:
            return int(self._node.count_publishers(topic_name))
        except Exception:
            return 0

    def shutdown(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._executor is not None and self._node is not None:
            with contextlib.suppress(Exception):
                self._executor.remove_node(self._node)
        if self._node is not None:
            with contextlib.suppress(Exception):
                self._node.destroy_node()
        self._executor = None
        self._node = None
        if self._owns_rclpy and rclpy is not None and rclpy.ok():
            with contextlib.suppress(Exception):
                rclpy.shutdown()
        self._owns_rclpy = False


def build_navigation_manager_node_name(pid: int) -> str:
    """Return the per-session unique ROS node name for the navigation manager.

    The touch panel embeds its own process id so two panel sessions never
    share a ROS node name and cannot register a duplicate in the same graph.
    """
    return f'{NAVIGATION_MANAGER_NODE_PREFIX}_{int(pid)}'


# Patterns used to detect leftover ``museum_navigation_manager`` processes.
# We match the launch script path and the installed node executable path; the
# ROS daemon name itself is derived from these processes, so pkill on the
# command line is sufficient to clear a stale registration.
NAVIGATION_MANAGER_CLEANUP_PATTERNS = (
    'museum_navigation_manager.launch.py',
    '/museum_navigation_manager/lib/museum_navigation_manager/museum_navigation_manager',
)


def kill_stale_navigation_managers(*, timeout_sec: float = NAVIGATION_MANAGER_CLEANUP_TIMEOUT_SEC) -> tuple[bool, str]:
    """Best-effort ``pkill`` sweep of leftover museum_navigation_manager processes.

    Returns ``(True, 'ok')`` when pkill either found a target and signaled it
    or found no target (return code 0 or 1). On any other return code, or on
    a ``subprocess.TimeoutExpired``, returns ``(False, reason)`` so the caller
    can surface a clear status and refuse to start a new manager.
    """
    try:
        for pattern in NAVIGATION_MANAGER_CLEANUP_PATTERNS:
            completed = subprocess.run(
                ['pkill', '-f', pattern],
                capture_output=True,
                timeout=timeout_sec,
                check=False,
            )
            if completed.returncode not in (0, 1):
                return False, f'pkill rc={completed.returncode} pattern={pattern!r}'
    except subprocess.TimeoutExpired:
        return False, f'pkill timed out after {timeout_sec:.1f}s'
    return True, 'ok'


class NavigationStatusBridge:
    def __init__(self, *, node_name: str, topic_name: str = NAVIGATION_STATUS_TOPIC):
        self.node_name = node_name
        self.topic_name = topic_name
        self._lock = threading.Lock()
        self._executor = None
        self._node = None
        self._thread = None
        self._owns_rclpy = False
        self._running = False
        self._latest_summary = None
        self._latest_summary_at = 0.0
        self.last_error = ''

    def start(self) -> None:
        if rclpy is None or Node is None or SingleThreadedExecutor is None or RosString is None:
            self.last_error = 'rclpy is unavailable'
            return
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                self._owns_rclpy = True
            self._node = Node(self.node_name)
            self._node.create_subscription(RosString, self.topic_name, self._on_status, 10)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._running = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self.last_error = str(exc)
            self._running = False
            with contextlib.suppress(Exception):
                if self._node is not None:
                    self._node.destroy_node()
            self._node = None
            if self._owns_rclpy and rclpy is not None and rclpy.ok():
                with contextlib.suppress(Exception):
                    rclpy.shutdown()
                self._owns_rclpy = False

    def _spin(self) -> None:
        while self._running and self._executor is not None:
            try:
                self._executor.spin_once(timeout_sec=0.2)
            except Exception as exc:
                self.last_error = str(exc)
                self._running = False
                break

    def _on_status(self, msg) -> None:
        with self._lock:
            self._latest_summary = msg.data.strip()
            self._latest_summary_at = time.monotonic()

    def latest_summary(self, *, max_age_sec: float | None = None) -> str | None:
        with self._lock:
            if not self._running and self.last_error:
                self._restart_locked()
            summary = self._latest_summary
            summary_at = self._latest_summary_at
        if not summary:
            return None
        if max_age_sec is not None and summary_at > 0.0 and (time.monotonic() - summary_at) > max_age_sec:
            return None
        return summary

    def restart(self) -> bool:
        """Tear down and recreate the bridge. Self-heal entry point.

        Acquires ``self._lock`` so it serialises against the spin thread and
        the UI thread that both touch ``_running`` / ``_node`` / ``_executor``.
        Does NOT call ``rclpy.shutdown()`` and does NOT call ``rclpy.init()``:
        the touch panel owns the rclpy context (or shares a pre-existing one),
        and restart must not disturb it.
        """
        with self._lock:
            return self._restart_locked()

    def _restart_locked(self) -> bool:
        """Tear down and recreate the bridge; caller must hold ``self._lock``."""
        self._running = False
        old_thread = self._thread
        self._thread = None
        if old_thread is not None:
            with contextlib.suppress(Exception):
                old_thread.join(timeout=1.0)
        if self._executor is not None and self._node is not None:
            with contextlib.suppress(Exception):
                self._executor.remove_node(self._node)
        if self._node is not None:
            with contextlib.suppress(Exception):
                self._node.destroy_node()
        self._executor = None
        self._node = None
        # rclpy is owned by the touch panel; do not init() or shutdown() here.
        if rclpy is None or Node is None or SingleThreadedExecutor is None or RosString is None:
            self.last_error = 'rclpy is unavailable'
            return False
        try:
            self._node = Node(self.node_name)
            self._node.create_subscription(RosString, self.topic_name, self._on_status, 10)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._running = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self.last_error = str(exc)
            self._running = False
            with contextlib.suppress(Exception):
                if self._node is not None:
                    self._node.destroy_node()
            self._node = None
            return False
        self.last_error = ''
        return True

    def publisher_count(self, topic_name: str) -> int:
        if self._node is None:
            return 0
        try:
            return int(self._node.count_publishers(topic_name))
        except Exception:
            return 0

    def subscriber_count(self, topic_name: str) -> int:
        if self._node is None:
            return 0
        try:
            return int(self._node.count_subscribers(topic_name))
        except Exception:
            return 0

    def shutdown(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._executor is not None and self._node is not None:
            with contextlib.suppress(Exception):
                self._executor.remove_node(self._node)
        if self._node is not None:
            with contextlib.suppress(Exception):
                self._node.destroy_node()
        self._executor = None
        self._node = None
        if self._owns_rclpy and rclpy is not None and rclpy.ok():
            with contextlib.suppress(Exception):
                rclpy.shutdown()
        self._owns_rclpy = False


class TopicTextBridge:
    def __init__(self, *, node_name: str, topic_name: str):
        self.node_name = node_name
        self.topic_name = topic_name
        self._lock = threading.Lock()
        self._executor = None
        self._node = None
        self._thread = None
        self._owns_rclpy = False
        self._running = False
        self._latest_text = None
        self._latest_text_at = 0.0
        self._history = deque(maxlen=8)
        self.last_error = ''

    def start(self) -> None:
        if rclpy is None or Node is None or SingleThreadedExecutor is None or RosString is None:
            self.last_error = 'rclpy is unavailable'
            return
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                self._owns_rclpy = True
            self._node = Node(self.node_name)
            self._node.create_subscription(RosString, self.topic_name, self._on_text, 10)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._running = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self.last_error = str(exc)
            self._running = False
            with contextlib.suppress(Exception):
                if self._node is not None:
                    self._node.destroy_node()
            self._node = None
            if self._owns_rclpy and rclpy is not None and rclpy.ok():
                with contextlib.suppress(Exception):
                    rclpy.shutdown()
                self._owns_rclpy = False

    def _spin(self) -> None:
        while self._running and self._executor is not None:
            try:
                self._executor.spin_once(timeout_sec=0.2)
            except Exception as exc:
                self.last_error = str(exc)
                self._running = False
                break

    def _on_text(self, msg) -> None:
        with self._lock:
            text = msg.data.strip()
            self._latest_text = text
            self._latest_text_at = time.monotonic()
            if text:
                self._history.appendleft((self._latest_text_at, text))

    def latest_text(self, *, max_age_sec: float | None = None) -> str | None:
        with self._lock:
            if not self._running and self.last_error:
                self._restart_locked()
            text = self._latest_text
            text_at = self._latest_text_at
        if not text:
            return None
        if max_age_sec is not None and text_at > 0.0 and (time.monotonic() - text_at) > max_age_sec:
            return None
        return text

    def latest_age_sec(self) -> float | None:
        with self._lock:
            text_at = self._latest_text_at
        if text_at <= 0.0:
            return None
        return max(0.0, time.monotonic() - text_at)

    def recent_history(self) -> list[tuple[float, str]]:
        with self._lock:
            return list(self._history)

    def publisher_count(self, topic_name: str | None = None) -> int:
        if self._node is None:
            return 0
        try:
            return int(self._node.count_publishers(topic_name or self.topic_name))
        except Exception:
            return 0

    def restart(self) -> bool:
        with self._lock:
            return self._restart_locked()

    def _restart_locked(self) -> bool:
        self._running = False
        old_thread = self._thread
        self._thread = None
        if old_thread is not None:
            with contextlib.suppress(Exception):
                old_thread.join(timeout=1.0)
        if self._executor is not None and self._node is not None:
            with contextlib.suppress(Exception):
                self._executor.remove_node(self._node)
        if self._node is not None:
            with contextlib.suppress(Exception):
                self._node.destroy_node()
        self._executor = None
        self._node = None
        if rclpy is None or Node is None or SingleThreadedExecutor is None or RosString is None:
            self.last_error = 'rclpy is unavailable'
            return False
        try:
            self._node = Node(self.node_name)
            self._node.create_subscription(RosString, self.topic_name, self._on_text, 10)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._running = True
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self.last_error = str(exc)
            self._running = False
            with contextlib.suppress(Exception):
                if self._node is not None:
                    self._node.destroy_node()
            self._node = None
            return False
        self.last_error = ''
        return True

    def shutdown(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._executor is not None and self._node is not None:
            with contextlib.suppress(Exception):
                self._executor.remove_node(self._node)
        if self._node is not None:
            with contextlib.suppress(Exception):
                self._node.destroy_node()
        self._executor = None
        self._node = None
        if self._owns_rclpy and rclpy is not None and rclpy.ok():
            with contextlib.suppress(Exception):
                rclpy.shutdown()
        self._owns_rclpy = False


class JsonStatusBridge(TopicTextBridge):
    def __init__(self, *, node_name: str, topic_name: str):
        super().__init__(node_name=node_name, topic_name=topic_name)
        self._latest_payload = None
        self._latest_payload_at = 0.0

    def _on_text(self, msg) -> None:
        super()._on_text(msg)
        payload_text = msg.data.strip()
        try:
            payload = json.loads(payload_text) if payload_text else {}
        except json.JSONDecodeError:
            payload = {'raw': payload_text}
        with self._lock:
            self._latest_payload = payload
            self._latest_payload_at = time.monotonic()

    def latest_payload(self, *, max_age_sec: float | None = None) -> dict | None:
        with self._lock:
            if not self._running and self.last_error:
                self._restart_locked()
            payload = self._latest_payload
            payload_at = self._latest_payload_at
        if payload is None:
            return None
        if max_age_sec is not None and payload_at > 0.0 and (time.monotonic() - payload_at) > max_age_sec:
            return None
        return payload


class TouchPanelApp:
    def __init__(self, args):
        self.args = args
        ports = (args.port,) if args.port else DEFAULT_PORTS
        self.chassis = ChassisSerial(ports=ports, baudrate=args.baudrate)
        self.closing_mode_process = ProcessHandle('closing_mode')
        self.tts_process = ProcessHandle('matcha_tts')
        self.asr_process = ProcessHandle('sensevoice_asr')
        self.network_camera_process = ProcessHandle('network_camera')
        self.annotation_process = ProcessHandle('museum_annotation')
        self.navigation_manager_process = ProcessHandle('museum_navigation_manager')
        self.debug_status_process = ProcessHandle('museum_debug_status')
        # Per-session unique ROS node name; used as `node_name` for the launch
        # file and as the lookup key for `_ros_node_registered`.
        self.navigation_manager_node_name = build_navigation_manager_node_name(os.getpid())
        self.navigation_status_bridge = NavigationStatusBridge(
            node_name=f'robot_touch_panel_status_bridge_{os.getpid()}',
        )
        self.navigation_status_bridge.start()
        self.debug_status_bridge = JsonStatusBridge(
            node_name=f'robot_touch_panel_debug_bridge_{os.getpid()}',
            topic_name=DEBUG_STATUS_TOPIC,
        )
        self.debug_status_bridge.start()
        self.device_state_bridge = JsonStatusBridge(
            node_name=f'robot_touch_panel_device_state_bridge_{os.getpid()}',
            topic_name=DEVICE_STATE_TOPIC,
        )
        self.device_state_bridge.start()
        self.asr_bridge = TopicTextBridge(
            node_name=f'robot_touch_panel_asr_bridge_{os.getpid()}',
            topic_name='/asr_text',
        )
        self.asr_bridge.start()
        self.tts_bridge = TopicTextBridge(
            node_name=f'robot_touch_panel_tts_bridge_{os.getpid()}',
            topic_name='/tts_text',
        )
        self.tts_bridge.start()
        self.mapping_terminal_process = ProcessHandle('originbot_mapping_terminal')
        self.serial_keyboard_process = ProcessHandle('chassis_keyboard')
        self.guide_config_path = '/root/robot_ws/src/museum_guide/config/museum_guide.yaml'
        try:
            self.guide_exhibit_choices = load_guide_exhibit_choices(self.guide_config_path)
        except Exception:
            self.guide_exhibit_choices = []
        self.guide_exhibit_shortcuts = build_guide_exhibit_shortcuts(self.guide_exhibit_choices)

        self.root = tk.Tk()
        self.root.title('机器人触摸控制面板')
        self.root.geometry(args.geometry)
        self.root.configure(bg=BG)
        if args.fullscreen:
            self.root.attributes('-fullscreen', True)
        self._configure_ttk_styles()

        self.status_text = tk.StringVar(value='就绪。串口未连接。')
        self.mode_text = tk.StringVar(value='首页')
        self.serial_text = tk.StringVar(value='串口: 未连接')
        self.motion_enabled = tk.BooleanVar(value=False)
        self.guide_navigation_status = tk.StringVar(value='导航状态: 未获取到状态')
        self.guide_device_state_text = tk.StringVar(value='讲解状态: 等待 /museum_guide/device_state')
        self.guide_selected_exhibit_id = tk.StringVar(value='')
        self.guide_selected_exhibit_name = tk.StringVar(value='未选择展品')
        self.guide_navigation_mode = tk.StringVar(value='导航执行器: 未启动')
        self.guide_avoidance_mode = tk.StringVar(value='避障模式: 默认关闭')
        self.debug_status_text = tk.StringVar(value='调试状态: 等待 /museum_debug/status')
        self.debug_meta_text = tk.StringVar(value='调试快照: 暂无')
        self.sound_activity_text = tk.StringVar(value='声音活动: 等待 /asr_text 与 /tts_text')
        self.sound_tts_text = tk.StringVar(value='TTS: 暂无输出')
        self.sound_asr_text = tk.StringVar(value='ASR: 暂无识别')
        self.sound_publisher_text = tk.StringVar(value='声音话题: 暂无发布者信息')
        self.refresh_toggle_text = tk.StringVar(value='暂停刷新')
        self.navigation_target_text = tk.StringVar(value=NAVIGATION_TARGET_PLACEHOLDER)
        self._guide_status_refresh_seq = 0
        self._debug_status_refresh_seq = 0
        self._sound_status_refresh_seq = 0
        self._refresh_paused = False

        self.light_mode = 1
        self.brightness = tk.IntVar(value=128)
        self.red = tk.IntVar(value=255)
        self.green = tk.IntVar(value=255)
        self.blue = tk.IntVar(value=255)
        self.effect_speed = 5
        self.effect_period = 5
        self.buzzer_on = False

        self._build_shell()
        self.show_home()
        self._schedule_debug_refresh(initial=True)
        self._schedule_sound_refresh(initial=True)
        self.root.protocol('WM_DELETE_WINDOW', self.quit_app)

    def _build_shell(self):
        header = tk.Frame(self.root, bg=BG)
        header.pack(fill='x', padx=12, pady=(10, 6))

        tk.Label(header, text='机器人控制面板', fg=TEXT, bg=BG, font=FONT_TITLE).pack(side='left')
        tk.Label(header, textvariable=self.mode_text, fg=ACCENT, bg=BG, font=FONT_SUBTITLE).pack(side='left', padx=18)
        tk.Label(header, textvariable=self.serial_text, fg=MUTED, bg=BG, font=FONT_SMALL).pack(side='right')
        body = tk.Frame(self.root, bg=BG)
        body.pack(fill='both', expand=True, padx=12, pady=4)

        self.nav_outer, self.nav = self._scrolled_frame(body, width=190, vertical=True, horizontal=False)
        self.nav_outer.pack(side='left', fill='y', padx=(0, 10))
        self.nav_outer.pack_propagate(False)

        self.content_outer, self.content = self._scrolled_frame(body, vertical=True, horizontal=False)
        self.content_outer.pack(side='left', fill='both', expand=True)

        footer = tk.Frame(self.root, bg=BG)
        footer.pack(fill='x', padx=12, pady=(4, 8))
        self._button(footer, '连接串口', self.connect_serial, width=10, bg=ACCENT, fg='#06211d').pack(side='left', padx=(0, 6))
        self._button(footer, '急停/停止', self.emergency_stop, width=10, bg=DANGER).pack(side='left', padx=6)
        self._button(footer, '返回首页', self.show_home, width=10).pack(side='left', padx=6)
        self._button(footer, '退出', self.quit_app, width=7, bg='#38445f').pack(side='left', padx=6)
        tk.Label(footer, textvariable=self.status_text, fg=MUTED, bg=BG, font=FONT_SMALL).pack(side='right')

        self._build_nav()

    def _configure_ttk_styles(self):
        style = ttk.Style(self.root)
        if 'clam' in style.theme_names():
            style.theme_use('clam')
        style.configure(
            NAVIGATION_TARGET_STYLE,
            foreground='#1f2a44',
            fieldbackground='#e7ecf3',
            background='#e7ecf3',
            bordercolor='#c8d2e0',
            lightcolor='#edf2f7',
            darkcolor='#d8e0ea',
            arrowcolor='#1f2a44',
            insertcolor='#1f2a44',
            padding=6,
        )
        style.map(
            NAVIGATION_TARGET_STYLE,
            fieldbackground=[('readonly', '#e7ecf3'), ('disabled', '#dce4ee')],
            background=[('readonly', '#e7ecf3'), ('disabled', '#dce4ee')],
            foreground=[('readonly', '#1f2a44'), ('disabled', '#7f8da3')],
            bordercolor=[('focus', '#c8d2e0'), ('readonly', '#c8d2e0')],
            lightcolor=[('readonly', '#edf2f7')],
            darkcolor=[('readonly', '#d8e0ea')],
            arrowcolor=[('readonly', '#1f2a44'), ('disabled', '#7f8da3')],
        )
        self.root.option_add('*TCombobox*Listbox.background', '#f3f6fb')
        self.root.option_add('*TCombobox*Listbox.foreground', '#1f2a44')
        self.root.option_add('*TCombobox*Listbox.selectBackground', '#d8e0ea')
        self.root.option_add('*TCombobox*Listbox.selectForeground', '#1f2a44')

    def _scrolled_frame(self, parent, width=None, vertical=True, horizontal=True):
        outer = tk.Frame(parent, bg=PANEL, width=width)
        canvas = tk.Canvas(outer, bg=PANEL, highlightthickness=0)
        inner = tk.Frame(canvas, bg=PANEL)
        window_id = canvas.create_window((0, 0), window=inner, anchor='nw')

        def update_scrollregion(_event=None):
            canvas.configure(scrollregion=canvas.bbox('all'))
            if not horizontal:
                canvas.itemconfigure(window_id, width=canvas.winfo_width())

        inner.bind('<Configure>', update_scrollregion)
        canvas.bind('<Configure>', update_scrollregion)

        canvas.grid(row=0, column=0, sticky='nsew')
        if vertical:
            vbar = ttk.Scrollbar(outer, orient='vertical', command=canvas.yview)
            vbar.grid(row=0, column=1, sticky='ns')
            canvas.configure(yscrollcommand=vbar.set)
        if horizontal:
            hbar = ttk.Scrollbar(outer, orient='horizontal', command=canvas.xview)
            hbar.grid(row=1, column=0, sticky='ew')
            canvas.configure(xscrollcommand=hbar.set)
        outer.rowconfigure(0, weight=1)
        outer.columnconfigure(0, weight=1)
        return outer, inner

    def _build_nav(self):
        for child in self.nav.winfo_children():
            child.destroy()
        tk.Label(self.nav, text='模式', fg=TEXT, bg=PANEL, font=FONT_CARD).pack(anchor='w', padx=12, pady=(12, 6))
        items = [
            ('首页', self.show_home),
            ('讲解模式', self.show_guide),
            ('导航模式', self.show_navigation_mode),
            ('调试状态', self.show_debug_panel),
            ('展品标注', self.show_annotation),
            ('建图与键盘', self.show_mapping),
            ('灯光模式', self.show_light),
            ('声音模块', self.show_buzzer),
            ('清馆模式', self.show_closing_mode),
            ('语音识别', self.show_asr),
            ('打开语音', self.show_voice),
            ('网络摄像', self.show_network_camera),
            ('底盘调试', self.show_chassis),
        ]
        for label, command in items:
            self._button(self.nav, label, command, width=11, height=2).pack(fill='x', padx=10, pady=5)

    def _button(self, parent, text=None, command=None, width=14, height=2, bg=CARD, fg=TEXT, wrap=True, textvariable=None):
        options = {
            'command': command,
            'height': height,
            'bg': bg,
            'fg': fg,
            'activebackground': CARD_ACTIVE,
            'activeforeground': TEXT,
            'relief': 'flat',
            'bd': 0,
            'font': FONT_BUTTON,
            'cursor': 'hand2',
            'justify': 'center',
        }
        if textvariable is not None:
            options['textvariable'] = textvariable
        else:
            options['text'] = text
        if width is not None:
            options['width'] = width
        button = tk.Button(parent, **options)
        if wrap:
            self._auto_wrap_button(button)
        return button

    def _auto_wrap_button(self, button):
        def update_wraplength(event):
            wraplength = max(40, event.width - BUTTON_WRAP_PADDING_PX)
            button.configure(wraplength=wraplength)

        button.bind('<Configure>', update_wraplength, add='+')

    def _auto_wrap_label(self, label, padding=LABEL_WRAP_PADDING_PX):
        def update_wraplength(event):
            wraplength = max(120, event.width - padding)
            label.configure(wraplength=wraplength)

        label.bind('<Configure>', update_wraplength, add='+')

    def _wrapped_label(self, parent, text, *, font, fg=MUTED, bg=PANEL, pady=(0, 0), justify='left'):
        label = tk.Label(
            parent,
            text=text,
            fg=fg,
            bg=bg,
            font=font,
            justify=justify,
            anchor='w',
        )
        label.pack(anchor='w', fill='x', pady=pady)
        self._auto_wrap_label(label)
        return label

    def _clear_content(self, mode):
        self.mode_text.set(mode)
        for child in self.content.winfo_children():
            child.destroy()

    def _section(self, title, subtitle=''):
        frame = tk.Frame(self.content, bg=PANEL)
        frame.pack(fill='both', expand=True, padx=16, pady=14)
        tk.Label(frame, text=title, fg=TEXT, bg=PANEL, font=FONT_TITLE).pack(anchor='w')
        if subtitle:
            self._wrapped_label(frame, subtitle, font=FONT_SUBTITLE, pady=(4, 18))
        return frame

    def _grid_buttons(self, frame, buttons, columns=3):
        grid = tk.Frame(frame, bg=PANEL)
        grid.pack(fill='x', pady=12)
        for index, item in enumerate(buttons):
            label, command = item[:2]
            color = item[2] if len(item) > 2 else CARD
            button = self._button(grid, label, command, width=None, height=3, bg=color)
            row, col = divmod(index, columns)
            button.grid(row=row, column=col, sticky='nsew', padx=8, pady=8)
        for col in range(columns):
            grid.columnconfigure(col, weight=1, uniform='button_grid')

    def show_home(self):
        self._clear_content('首页')
        frame = self._section('选择工作模式', '触摸左侧或下方卡片进入对应功能。底部急停始终可用。')
        cards = [
            ('讲解模式', self.show_guide, '#375a7f'),
            ('导航模式', self.show_navigation_mode, '#4b7f52'),
            ('调试状态', self.show_debug_panel, '#4b6cb7'),
            ('展品标注', self.show_annotation, '#5573c7'),
            ('建图与键盘', self.show_mapping, '#3f7f6f'),
            ('灯光模式', self.show_light, '#6d5dfc'),
            ('声音模块', self.show_buzzer, '#c77dff'),
            ('清馆模式', self.show_closing_mode, '#c76f3f'),
            ('语音识别', self.show_asr, '#5d8aa8'),
            ('打开语音', self.show_voice, '#4b7f9f'),
            ('网络摄像', self.show_network_camera, '#3f8f7f'),
            ('底盘调试', self.show_chassis, '#8d5b40'),
        ]
        self._grid_buttons(frame, cards, columns=3)

    def _systemctl(self, action, service):
        """Manage museum services via direct process control.
        Logs to /tmp/museum_ctl.log for diagnostics.
        """
        import os, signal, subprocess, time as _time
        LOG = '/tmp/museum_ctl.log'

        def _log(msg):
            with open(LOG, 'a') as lf:
                lf.write(f'[{_time.strftime("%H:%M:%S")}] {msg}\n')

        svc_name = service.replace('museum-', '')
        act_name = {'start': '启动', 'stop': '关闭', 'restart': '重启'}.get(action, action)
        self.set_status(f'正在{act_name}{svc_name}...')
        self.root.update_idletasks()

        PIDFILE = f'/tmp/{service}.pid'

        if action == 'stop':
            _log(f'STOP {service}')
            # Kill via PID file
            if os.path.exists(PIDFILE):
                try:
                    with open(PIDFILE) as pf:
                        pid = int(pf.read().strip())
                    try:
                        os.kill(pid, signal.SIGTERM)
                        _time.sleep(0.5)
                        os.kill(pid, 0)
                        os.kill(pid, signal.SIGKILL)
                        _time.sleep(0.3)
                    except OSError:
                        pass
                except (ValueError, OSError, ProcessLookupError):
                    pass
                os.remove(PIDFILE)
            # Fallback: pkill
            if service == 'museum-ui':
                subprocess.run(['pkill', '-f', 'ros2 run museum_ui museum_ui'],
                               capture_output=True, timeout=5)
            else:
                subprocess.run(['pkill', '-f', 'chromium'],
                               capture_output=True, timeout=5)
            _time.sleep(0.5)
            alive = subprocess.run(['pgrep', '-f',
                'ros2 run museum_ui' if service == 'museum-ui' else 'chromium'],
                capture_output=True).returncode == 0
            msg = f'{act_name}{svc_name}' + ('失败: 进程仍在运行' if alive else '成功')
            _log(msg)
            self.set_status(msg)
            return

        if action == 'start':
            _log(f'START {service}')
            # Kill any existing instance
            if os.path.exists(PIDFILE):
                try:
                    with open(PIDFILE) as pf:
                        os.kill(int(pf.read().strip()), signal.SIGTERM)
                except Exception:
                    pass
                os.remove(PIDFILE)
            if service == 'museum-ui':
                subprocess.run(['pkill', '-f', 'ros2 run museum_ui museum_ui'],
                               capture_output=True, timeout=5)
            else:
                subprocess.run(['pkill', '-f', 'chromium'],
                               capture_output=True, timeout=5)
            _time.sleep(0.5)

            try:
                if service == 'museum-ui':
                    cmd = ('source /opt/ros/humble/setup.bash && '
                           'source /root/robot_ws/install/setup.bash && '
                           'ros2 run museum_ui museum_ui')
                    out = open('/tmp/museum_ui_stdout.log', 'w')
                    err = open('/tmp/museum_ui_stderr.log', 'w')
                else:
                    # Xauth for kiosk
                    xa = '/var/run/lightdm/root/:0'
                    if os.path.exists(xa):
                        subprocess.run(f'xauth -f {xa} extract - :0 | xauth merge -',
                                       shell=True, capture_output=True, timeout=5)
                    cmd = ('export DISPLAY=:0 XAUTHORITY=/root/.Xauthority && '
                           '/snap/bin/chromium --no-sandbox --kiosk --no-first-run '
                           '--disable-infobars --disable-session-crashed-bubble '
                           '--incognito http://localhost:8765')
                    out = open('/tmp/kiosk_stdout.log', 'w')
                    err = open('/tmp/kiosk_stderr.log', 'w')

                proc = subprocess.Popen(['bash', '-c', cmd],
                                        stdout=out, stderr=err,
                                        preexec_fn=os.setpgrp)
                with open(PIDFILE, 'w') as pf:
                    pf.write(str(proc.pid))

                # Readiness check: wait for HTTP server (museum-ui) or just verify alive (kiosk)
                if service == 'museum-ui':
                    import urllib.request
                    ready = False
                    for attempt in range(8):
                        _time.sleep(1)
                        self.set_status(f'正在{act_name}{svc_name}... ({attempt+1}/8)')
                        self.root.update_idletasks()
                        try:
                            os.kill(proc.pid, 0)
                            urllib.request.urlopen('http://localhost:8765/api/state', timeout=2)
                            ready = True
                            break
                        except Exception:
                            continue
                    if ready:
                        msg = f'{act_name}{svc_name}成功 (PID={proc.pid})'
                    else:
                        msg = f'{act_name}{svc_name}失败: HTTP服务未就绪, see /tmp/{service}_stderr.log'
                else:
                    self.set_status(f'正在{act_name}{svc_name}...')
                    self.root.update_idletasks()
                    _time.sleep(3)
                    try:
                        os.kill(proc.pid, 0)
                        msg = f'{act_name}{svc_name}成功 (PID={proc.pid})'
                    except OSError:
                        msg = f'{act_name}{svc_name}失败: 进程已退出, see /tmp/{service}_stderr.log'

                _log(msg)
                self.set_status(msg)
            except Exception as exc:
                msg = f'{act_name}{svc_name}异常: {exc}'
                _log(f'EXCEPTION: {exc}')
                self.set_status(msg)



    def show_guide(self):
        self._clear_content('讲解模式')
        frame = self._section('讲解模式', '控制导览 UI 后端、前端全屏显示，以及到达展品后的讲解启动。\n退出讲解请在浏览器界面点击"退出"按钮。')
        self._grid_buttons(frame, [
            ('启动后端服务', lambda: self._systemctl('start', 'museum-ui'), '#4b7f52'),
            ('关闭后端服务', lambda: self._systemctl('stop', 'museum-ui'), DANGER),
            ('打开讲解前端', lambda: self._systemctl('start', 'museum-kiosk'), '#375a7f'),
            ('关闭讲解前端', lambda: self._systemctl('stop', 'museum-kiosk'), '#38445f'),
        ], columns=2)
        guide_state_frame = tk.LabelFrame(frame, text='讲解业务状态', bg=PANEL, fg=TEXT, font=FONT_BUTTON, bd=1, relief='solid')
        guide_state_frame.pack(fill='x', pady=14)
        tk.Label(
            guide_state_frame,
            textvariable=self.guide_device_state_text,
            fg=ACCENT,
            bg=PANEL,
            font=FONT_SUBTITLE,
            justify='left',
            anchor='w',
        ).pack(anchor='w', fill='x', padx=12, pady=(10, 8))
        self._grid_buttons(guide_state_frame, [
            ('刷新讲解状态', self.refresh_guide_device_state, '#375a7f'),
            ('开始讲解', self.start_current_exhibit_speaking, '#4b7f52'),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示：打开讲解前端只负责显示浏览器；“开始讲解”会向 /museum_guide/start_speaking 发送 current_exhibit，只有到达展品后才可用。导航管理、展品跳转、巡航和导航状态刷新已移到同级“导航模式”页面。',
            font=FONT_SMALL,
            pady=12,
        )
        self.root.after(50, self.refresh_guide_device_state)

    def show_navigation_mode(self):
        self._clear_content('导航模式')
        frame = self._section('导航模式', '先启动导航环境，在 RViz 完成 2D Pose Estimate 后，再从下拉框选择展品 1 / 2 / 3。')
        nav_frame = tk.LabelFrame(frame, text='展品导航', bg=PANEL, fg=TEXT, font=FONT_BUTTON, bd=1, relief='solid')
        nav_frame.pack(fill='x', pady=14)
        controls = tk.Frame(nav_frame, bg=PANEL)
        controls.pack(fill='x', padx=12, pady=(12, 6))
        self._button(controls, '启动导航环境', self.start_navigation_environment, width=12, height=2, bg='#5d8aa8').grid(
            row=0,
            column=0,
            sticky='ew',
            padx=(0, 8),
            pady=8,
        )
        target_labels = [shortcut['label'] for shortcut in self.guide_exhibit_shortcuts]
        self.navigation_target_text.set(NAVIGATION_TARGET_PLACEHOLDER if target_labels else '暂无展品选项')
        target_selector = ttk.Combobox(
            controls,
            textvariable=self.navigation_target_text,
            values=target_labels,
            state='readonly' if target_labels else 'disabled',
            font=FONT_BUTTON,
            style=NAVIGATION_TARGET_STYLE,
        )
        target_selector.grid(row=1, column=0, columnspan=3, sticky='ew', padx=(0, 8), pady=(6, 8))
        target_selector.bind('<<ComboboxSelected>>', self.on_navigation_target_selected, add='+')
        self._button(controls, '前往', self.confirm_guide_navigation, width=8, height=2, bg='#4b7f52').grid(
            row=1,
            column=3,
            sticky='ew',
            padx=(8, 0),
            pady=(6, 8),
        )
        self._button(controls, '结束导航进程', self.stop_navigation_environment, width=12, height=2, bg='#38445f').grid(
            row=0,
            column=1,
            sticky='ew',
            padx=(8, 0),
            pady=8,
        )
        controls.columnconfigure(0, weight=0)
        controls.columnconfigure(1, weight=0)
        controls.columnconfigure(2, weight=1)
        controls.columnconfigure(3, weight=0)
        mode_label = tk.Label(
            nav_frame,
            textvariable=self.guide_navigation_mode,
            fg=ACCENT,
            bg=PANEL,
            font=FONT_SUBTITLE,
            justify='left',
            anchor='w',
        )
        mode_label.pack(anchor='w', fill='x', padx=12, pady=(8, 0))
        avoidance_label = tk.Label(
            nav_frame,
            textvariable=self.guide_avoidance_mode,
            fg=ACCENT,
            bg=PANEL,
            font=FONT_SMALL,
            justify='left',
            anchor='w',
        )
        avoidance_label.pack(anchor='w', fill='x', padx=12, pady=(6, 0))
        selected_label = tk.Label(
            nav_frame,
            textvariable=self.guide_selected_exhibit_name,
            fg=ACCENT,
            bg=PANEL,
            font=FONT_SUBTITLE,
            justify='left',
            anchor='w',
        )
        selected_label.pack(anchor='w', fill='x', padx=12, pady=(8, 4))
        status_label = tk.Label(
            nav_frame,
            textvariable=self.guide_navigation_status,
            fg=TEXT,
            bg=PANEL,
            font=FONT_SMALL,
            justify='left',
            anchor='w',
        )
        status_label.pack(anchor='w', fill='x', padx=12, pady=(0, 8))
        self._wrapped_label(
            frame,
            '提示：启动导航环境会先拉起导航底座，再启动 Nav2 导航管理。\n完成 2D Pose Estimate 后，再从下拉框选择展品 1 / 2 / 3，下拉选择会直接发送导航请求。\n结束导航进程会同时停止导航管理和导航底座。',
            font=FONT_SMALL,
            pady=12,
        )
        self.root.after(50, self.refresh_navigation_status)

    def show_light(self):
        self._clear_content('灯光模式')
        frame = self._section('灯光模式', '单色模式可用 RGB 三色滑条；其他模式使用颜色预设和亮度缩放。')
        self._grid_buttons(frame, [
            ('单色', lambda: self.send_light_mode(1)),
            ('呼吸', lambda: self.send_light_mode(2)),
            ('彩色', lambda: self.send_light_mode(3)),
            ('警灯', lambda: self.send_light_mode(4)),
            ('亮度保存', self.save_light, '#5d8aa8'),
            ('灯带关闭', self.light_off, DANGER),
        ])

        rgb_frame = tk.LabelFrame(frame, text='单色 RGB 调节', bg=PANEL, fg=TEXT, font=FONT_BUTTON, bd=1, relief='solid')
        rgb_frame.pack(fill='x', pady=14)
        self._rgb_slider(rgb_frame, 'R', self.red, '#ff5c5c')
        self._rgb_slider(rgb_frame, 'G', self.green, '#63d471')
        self._rgb_slider(rgb_frame, 'B', self.blue, '#64a6ff')
        self._slider(frame, '亮度', 0, 255, self.brightness.get(), self.on_brightness_changed)

        preset_frame = tk.Frame(frame, bg=PANEL)
        preset_frame.pack(fill='x', pady=8)
        for index, (name, rgb) in enumerate(COLOR_PRESETS):
            button = self._button(preset_frame, name, lambda rgb=rgb: self.apply_color(rgb), width=9, height=2)
            button.grid(row=index // 4, column=index % 4, sticky='nsew', padx=6, pady=6)
        for col in range(4):
            preset_frame.columnconfigure(col, weight=1)

    def show_buzzer(self):
        self._clear_content('声音模块')
        frame = self._section('声音模块', '统一查看蜂鸣器、语音识别和语音播报活动，快速判断“听不到”还是“说不出”。')
        self._grid_buttons(frame, [
            ('短鸣', lambda: self.safe_chassis(lambda: self.chassis.beep(0.12), '短鸣完成')),
            ('双鸣', lambda: self.safe_chassis(lambda: self.chassis.beep(0.12, repeat=2), '双鸣完成')),
            ('长鸣', lambda: self.safe_chassis(lambda: self.chassis.beep(0.8), '长鸣完成')),
            ('开/关', self.toggle_buzzer, '#5d8aa8'),
        ], columns=2)
        activity_frame = tk.LabelFrame(frame, text='声音活动', bg=PANEL, fg=TEXT, font=FONT_BUTTON, bd=1, relief='solid')
        activity_frame.pack(fill='x', pady=14)
        tk.Label(activity_frame, textvariable=self.sound_activity_text, fg=ACCENT, bg=PANEL, font=FONT_SUBTITLE, justify='left', anchor='w').pack(fill='x', padx=12, pady=(10, 6))
        tk.Label(activity_frame, textvariable=self.sound_publisher_text, fg=MUTED, bg=PANEL, font=FONT_SMALL, justify='left', anchor='w').pack(fill='x', padx=12, pady=(0, 6))
        tk.Label(activity_frame, textvariable=self.sound_asr_text, fg=TEXT, bg=PANEL, font=FONT_SMALL, justify='left', anchor='w').pack(fill='x', padx=12, pady=(0, 4))
        tk.Label(activity_frame, textvariable=self.sound_tts_text, fg=TEXT, bg=PANEL, font=FONT_SMALL, justify='left', anchor='w').pack(fill='x', padx=12, pady=(0, 10))

    def show_debug_panel(self):
        self._clear_content('调试状态')
        frame = self._section('统一调试状态面板', '聚合 museum 关键 topic，快速查看导航、定位、讲解、指向和底盘状态。')
        self._grid_buttons(frame, [
            ('启动调试聚合', self.start_debug_status, '#4b7f52'),
            ('关闭调试聚合', self.stop_debug_status, '#38445f'),
            ('立即刷新', self.refresh_debug_status, '#375a7f'),
        ], columns=3)
        summary = tk.LabelFrame(frame, text='状态总览', bg=PANEL, fg=TEXT, font=FONT_BUTTON, bd=1, relief='solid')
        summary.pack(fill='x', pady=(0, 14))
        tk.Label(summary, textvariable=self.debug_status_text, fg=ACCENT, bg=PANEL, font=FONT_SUBTITLE, justify='left', anchor='w').pack(fill='x', padx=12, pady=(10, 6))
        tk.Label(summary, textvariable=self.debug_meta_text, fg=MUTED, bg=PANEL, font=FONT_SMALL, justify='left', anchor='w').pack(fill='x', padx=12, pady=(0, 10))
        self.root.after(50, self.refresh_debug_status)

    def start_debug_status(self):
        if self.debug_status_process.running:
            self.set_status('调试聚合已在运行')
            return
        command = self._workspace_command('exec ros2 run museum_navigation_manager museum_debug_status')
        started = self.debug_status_process.start(command, startup_wait_sec=1.5)
        if started:
            self.set_status(f'调试聚合已启动，日志: {self.debug_status_process.log_path}')
        else:
            reason = self.debug_status_process.last_error.splitlines()[-1] if self.debug_status_process.last_error else '请查看日志'
            self.set_status(f'调试聚合启动失败: {reason}；日志: {self.debug_status_process.log_path}')

    def stop_debug_status(self):
        stopped = self.debug_status_process.stop()
        if stopped:
            self.set_status('调试聚合已停止')
        else:
            self.set_status('调试聚合未由面板启动')

    def show_closing_mode(self):
        self._clear_content('清馆模式')
        frame = self._section(
            '清馆模式',
            '前进 0.5 米后原地旋转检查人体，发现人员后停车蜂鸣并语音提醒。',
        )
        self.closing_state = tk.StringVar(value='当前状态: 空闲')
        tk.Label(frame, textvariable=self.closing_state, fg=ACCENT, bg=PANEL, font=FONT_SUBTITLE).pack(anchor='w', pady=(4, 12))
        self.closing_environment_text = tk.StringVar()
        self._refresh_closing_environment_status()
        tk.Label(frame, textvariable=self.closing_environment_text, fg=WARNING, bg=PANEL, font=FONT_SUBTITLE).pack(anchor='w', pady=(0, 12))
        self.closing_progress_text = tk.StringVar(value='路线进度: 0%')
        tk.Label(frame, textvariable=self.closing_progress_text, fg=TEXT, bg=PANEL, font=FONT_SUBTITLE).pack(anchor='w')
        self._grid_buttons(frame, [
            ('启动环境', self.start_closing_environment, '#4b7f52'),
            ('关闭环境', self.stop_closing_environment, '#38445f'),
            ('启动清馆', self.start_closing_mode, DANGER),
            ('停止清馆', self.stop_closing_mode, '#5d8aa8'),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示: “启动环境”会一键打开网络摄像和语音播报，供清馆的人体识别与离馆提醒使用。\n启动清馆后底盘会先亮警灯，前进 0.5 米后原地旋转检查。\n只在旋转检查阶段触发人体识别；发现人后停车、蜂鸣 3 秒、播报“时间到了请离开场馆”，然后再前进 0.5 米。',
            font=FONT_SMALL,
            pady=12,
        )

    def show_annotation(self):
        self._clear_content('展品标注')
        frame = self._section(
            '展品标注工具',
            '打开或关闭 museum_pointing_selector_gui 标注窗口。该工具会在桌面上打开独立 GUI。',
        )
        self._grid_buttons(frame, [
            ('打开标注界面', self.start_annotation, '#4b7f52'),
            ('关闭标注界面', self.stop_annotation, DANGER),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示: 标注界面会单独弹窗。可在其中编辑 pose / region，并保存到 semantic_map.yaml。\n日志: /tmp/robot_touch_panel_museum_annotation.log',
            font=FONT_SMALL,
            pady=12,
        )

    def show_mapping(self):
        self._clear_content('建图与键盘')
        frame = self._section(
            '建图与键盘控制',
            '建图流程会在独立终端中启动 SLAM、RViz 和 WASD 键盘控制。串口键盘调试也会在独立终端中打开。',
        )
        self._grid_buttons(frame, [
            ('打开建图终端', self.start_mapping_terminal, '#4b7f52'),
            ('停止建图', self.stop_mapping_terminal, DANGER),
            ('打开串口键盘', self.start_serial_keyboard, '#5d8aa8'),
            ('关闭串口键盘', self.stop_serial_keyboard, '#38445f'),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示: 建图终端里用 w/a/s/d 控制小车，q 退出后会自动保存 museum_map。\n串口键盘工具默认不发送运动，除非显式使用 --enable-drive。\n日志: /tmp/robot_touch_panel_originbot_mapping_terminal.log 和 /tmp/robot_touch_panel_chassis_keyboard.log',
            font=FONT_SMALL,
            pady=12,
        )

    def show_voice(self):
        self._clear_content('打开语音')
        frame = self._section(
            '语音播报模块',
            '启动或关闭 matcha_tts。清馆、讲解等模块发布 /tts_text 后由这里播放声音。',
        )
        self._grid_buttons(frame, [
            ('打开语音', self.start_voice_tts, '#4b7f52'),
            ('关闭语音', self.stop_voice_tts, DANGER),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示: 打开前会执行 robot_audio_apply，并使用 PLAYBACK_DEVICE 作为播放设备。\n日志: /tmp/robot_touch_panel_matcha_tts.log',
            font=FONT_SMALL,
            pady=12,
        )

    def show_asr(self):
        self._clear_content('语音识别')
        frame = self._section(
            '语音识别模块',
            '启动或关闭 sensevoice_ros2。识别结果发布到 /asr_text。',
        )
        self._grid_buttons(frame, [
            ('打开识别', self.start_asr, '#4b7f52'),
            ('关闭识别', self.stop_asr, DANGER),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示: 使用 ASR_DEVICE 作为麦克风设备，识别文本发布到 /asr_text。\n日志: /tmp/robot_touch_panel_sensevoice_asr.log',
            font=FONT_SMALL,
            pady=12,
        )

    def show_network_camera(self):
        self._clear_content('网络摄像')
        frame = self._section(
            '网络摄像',
            '启动 USB 摄像头、人体检测和 websocket 网页显示。网页会叠加人体识别效果。',
        )
        self._grid_buttons(frame, [
            ('打开网络摄像', self.start_network_camera, '#4b7f52'),
            ('关闭网络摄像', self.stop_network_camera, DANGER),
        ], columns=2)
        self._wrapped_label(
            frame,
            '提示: 默认摄像头 /dev/video0，网页地址会显示在底部状态栏。\n日志: /tmp/robot_touch_panel_network_camera.log',
            font=FONT_SMALL,
            pady=12,
        )

    def show_chassis(self):
        self._clear_content('底盘调试')
        frame = self._section('底盘调试模式', 'IMU/车型命令可直接发送；低速前进需要先开启运动许可。')
        check = tk.Checkbutton(
            frame,
            text='允许运动控制',
            variable=self.motion_enabled,
            bg=PANEL,
            fg=WARNING,
            selectcolor=BG,
            activebackground=PANEL,
            activeforeground=WARNING,
            font=FONT_BUTTON,
        )
        check.pack(anchor='w', pady=10)
        self._grid_buttons(frame, [
            ('IMU 校准', lambda: self.safe_chassis(self.chassis.calibrate_imu, '已发送 IMU 校准')),
            ('车型校验', lambda: self.safe_chassis(self.chassis.check_model, '已发送车型校验')),
            ('低速前进', self.low_speed_forward, WARNING),
            ('停止', self.stop_motion, DANGER),
        ], columns=2)

    def _slider(self, parent, label, start, end, value, command):
        box = tk.Frame(parent, bg=PANEL)
        box.pack(fill='x', pady=12)
        tk.Label(box, text=label, fg=TEXT, bg=PANEL, font=FONT_BUTTON).pack(anchor='w')
        scale = ttk.Scale(box, from_=start, to=end, orient='horizontal', command=command)
        scale.set(value)
        scale.pack(fill='x', pady=6)
        return scale

    def _rgb_slider(self, parent, label, variable, color):
        box = tk.Frame(parent, bg=PANEL)
        box.pack(fill='x', padx=14, pady=7)
        tk.Label(box, text=label, fg=color, bg=PANEL, font=FONT_BUTTON, width=3).pack(side='left')
        scale = ttk.Scale(box, from_=0, to=255, orient='horizontal')
        scale.set(variable.get())
        scale.configure(command=lambda value, var=variable: self.on_rgb_changed(var, value))
        scale.pack(side='left', fill='x', expand=True, padx=8)

    def on_rgb_changed(self, variable, value):
        variable.set(round(float(value)))
        self.light_mode = 1
        self.send_light_mode(1)

    def connect_serial(self):
        try:
            port = self.chassis.connect()
            self.serial_text.set(f'串口: {port}')
            self.set_status(f'已连接 {port}')
        except Exception as exc:
            self.set_status(f'串口连接失败: {exc}')

    def set_status(self, text):
        self.status_text.set(text)

    def toggle_refresh_updates(self):
        self._refresh_paused = not self._refresh_paused
        if self._refresh_paused:
            self.refresh_toggle_text.set('恢复刷新')
            self.set_status('已暂停周期刷新，方便滑动和选模块')
            return
        self.refresh_toggle_text.set('暂停刷新')
        self.set_status('已恢复周期刷新')
        self._schedule_debug_refresh(initial=True)
        self._schedule_sound_refresh(initial=True)

    def _periodic_refresh_enabled(self) -> bool:
        return not self._refresh_paused

    def _workspace_command(self, command):
        return f'cd /root/robot_ws && source envs.sh && {command}'

    def _schedule_debug_refresh(self, *, initial: bool = False):
        if not self._periodic_refresh_enabled():
            return
        delay_ms = 50 if initial else 1000
        self.root.after(delay_ms, self.refresh_debug_status)

    def refresh_debug_status(self):
        if not self._periodic_refresh_enabled():
            return
        try:
            self._debug_status_refresh_seq += 1
            refresh_seq = self._debug_status_refresh_seq
            payload = self._latest_debug_status_payload()
            self._apply_debug_status_refresh(refresh_seq, payload)
        except Exception as exc:
            self.debug_status_text.set(f'调试状态异常: {exc}')
        finally:
            self._schedule_debug_refresh()

    def _latest_debug_status_payload(self) -> dict | None:
        bridge = getattr(self, 'debug_status_bridge', None)
        if bridge is None:
            return None
        return bridge.latest_payload(max_age_sec=DEBUG_STATUS_STALE_SEC)

    def _apply_debug_status_refresh(self, refresh_seq: int, payload: dict | None) -> None:
        if refresh_seq != self._debug_status_refresh_seq:
            return
        if not payload:
            bridge_error = getattr(self.debug_status_bridge, 'last_error', '')
            extra = f' (bridge: {bridge_error})' if bridge_error else ''
            self.debug_status_text.set(f'调试状态: 等待 /museum_debug/status{extra}')
            self.debug_meta_text.set('调试快照: 暂无可用聚合数据')
            return
        topics = payload.get('topics', {}) if isinstance(payload, dict) else {}
        nav = self._topic_value_text(topics.get('navigation_status_summary'))
        sign = self._topic_value_text(topics.get('sign'))
        pointing = self._topic_value_text(topics.get('museum_pointing_debug'))
        nav_status = topics.get('navigation_status', {}).get('value') if isinstance(topics.get('navigation_status'), dict) else None
        nav_debug = topics.get('navigation_debug', {}).get('value') if isinstance(topics.get('navigation_debug'), dict) else None
        amcl = topics.get('amcl_pose', {}).get('value') if isinstance(topics.get('amcl_pose'), dict) else None
        cmd_vel = topics.get('cmd_vel', {}).get('value') if isinstance(topics.get('cmd_vel'), dict) else None
        odom = topics.get('odom', {}).get('value') if isinstance(topics.get('odom'), dict) else None
        debug_lines = [
            f'导航: {nav}',
            f'展品触发: {sign}',
            f'指向调试: {self._compact_value(pointing)}',
        ]
        if isinstance(nav_status, dict):
            debug_lines.append(
                f"目标: id={nav_status.get('active_exhibit_id', '--')} name={nav_status.get('active_target_name', '--')} "
                f"x={nav_status.get('target_x', '--')} y={nav_status.get('target_y', '--')} yaw={nav_status.get('target_yaw', '--')}"
            )
        if isinstance(amcl, dict):
            debug_lines.append(
                f"定位: x={amcl.get('x', '--')} y={amcl.get('y', '--')} yaw={amcl.get('yaw', '--')} cov_xy={amcl.get('covariance_xy', '--')} cov_yaw={amcl.get('covariance_yaw', '--')}"
            )
        if isinstance(nav_debug, dict):
            debug_lines.append(
                f"偏差: dx={nav_debug.get('dx', '--')} dy={nav_debug.get('dy', '--')} dyaw={nav_debug.get('dyaw', '--')}"
            )
        if isinstance(cmd_vel, dict):
            debug_lines.append(
                f"命令: vx={cmd_vel.get('linear_x', '--')} vy={cmd_vel.get('linear_y', '--')} wz={cmd_vel.get('angular_z', '--')}"
            )
        if isinstance(odom, dict):
            debug_lines.append(
                f"里程: x={odom.get('x', '--')} y={odom.get('y', '--')} yaw={odom.get('yaw', '--')} "
                f"vx={odom.get('linear_x', '--')} vy={odom.get('linear_y', '--')} wz={odom.get('angular_z', '--')}"
            )
        self.debug_status_text.set('\n'.join(debug_lines))
        generated_at = payload.get('generated_at', '暂无') if isinstance(payload, dict) else '暂无'
        publishers = payload.get('publisher_counts', {}) if isinstance(payload, dict) else {}
        self.debug_meta_text.set(
            f'调试快照: {generated_at} · 发布者 sign={publishers.get("/sign", 0)} asr={publishers.get("/asr_text", 0)} tts={publishers.get("/tts_text", 0)} bat={publishers.get("/bat_vol", 0)}'
        )

    def _topic_value_text(self, payload: object) -> str:
        if not isinstance(payload, dict):
            return '暂无'
        return self._compact_value(payload.get('value'))

    def _compact_value(self, value: object) -> str:
        if value is None:
            return '暂无'
        if isinstance(value, dict):
            if 'raw' in value:
                return str(value.get('raw') or '暂无')
            if 'state' in value:
                reason = value.get('reason') or ''
                exhibit_id = value.get('exhibit_id') or value.get('candidate_exhibit_id') or ''
                return f"{value.get('state')} {reason} {exhibit_id}".strip()
            text = json.dumps(value, ensure_ascii=False, sort_keys=True)
            return text if len(text) <= 140 else f'{text[:137]}...'
        if isinstance(value, list):
            text = json.dumps(value, ensure_ascii=False)
            return text if len(text) <= 140 else f'{text[:137]}...'
        text = str(value).strip()
        return text if text else '暂无'

    def _schedule_sound_refresh(self, *, initial: bool = False):
        if not self._periodic_refresh_enabled():
            return
        delay_ms = 50 if initial else 1000
        self.root.after(delay_ms, self.refresh_sound_activity)

    def refresh_sound_activity(self):
        if not self._periodic_refresh_enabled():
            return
        try:
            self._sound_status_refresh_seq += 1
            refresh_seq = self._sound_status_refresh_seq
            self._apply_sound_activity_refresh(refresh_seq)
        except Exception as exc:
            self.sound_activity_text.set(f'声音活动异常: {exc}')
        finally:
            self._schedule_sound_refresh()

    def _apply_sound_activity_refresh(self, refresh_seq: int) -> None:
        if refresh_seq != self._sound_status_refresh_seq:
            return
        asr_text = self.asr_bridge.latest_text(max_age_sec=120.0)
        tts_text = self.tts_bridge.latest_text(max_age_sec=120.0)
        asr_age = self.asr_bridge.latest_age_sec()
        tts_age = self.tts_bridge.latest_age_sec()
        asr_part = 'ASR 最近无识别'
        if asr_text:
            asr_part = f'ASR {self._format_age(asr_age)}前: {self._trim_text(asr_text)}'
        tts_part = 'TTS 最近无播报'
        if tts_text:
            tts_part = f'TTS {self._format_age(tts_age)}前: {self._trim_text(tts_text)}'
        self.sound_activity_text.set(f'声音活动: {asr_part} ｜ {tts_part}')
        self.sound_asr_text.set(f'ASR: {self._trim_text(asr_text) if asr_text else "暂无识别文本"}')
        self.sound_tts_text.set(f'TTS: {self._trim_text(tts_text) if tts_text else "暂无播报文本"}')
        self.sound_publisher_text.set(
            f'声音话题: /asr_text 发布者 {self.asr_bridge.publisher_count()} 个 ｜ /tts_text 发布者 {self.tts_bridge.publisher_count()} 个'
        )

    def _trim_text(self, text: str | None, *, limit: int = 80) -> str:
        if not text:
            return ''
        return text if len(text) <= limit else f'{text[:limit - 3]}...'

    def _format_age(self, age_sec: float | None) -> str:
        if age_sec is None:
            return '--'
        if age_sec < 1.0:
            return '<1秒'
        if age_sec < 60.0:
            return f'{int(age_sec)}秒'
        minutes = int(age_sec // 60.0)
        seconds = int(age_sec % 60.0)
        return f'{minutes}分{seconds}秒'

    def _ros_topic_once(self, topic_name):
        command = self._workspace_command(f'ros2 topic echo {shlex.quote(topic_name)} --once')
        try:
            completed = subprocess.run(
                ['bash', '-lc', command],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f'timed out reading {topic_name} after {exc.timeout:.1f}s') from exc
        if completed.returncode != 0:
            raise RuntimeError(completed.stderr.strip() or completed.stdout.strip() or f'failed to read {topic_name}')
        return completed.stdout

    def _latest_navigation_status_summary(self):
        bridge = getattr(self, 'navigation_status_bridge', None)
        if bridge is not None:
            summary = bridge.latest_summary(max_age_sec=NAVIGATION_STATUS_STALE_SEC)
            if summary:
                return summary
            if not self._navigation_manager_available():
                return None
        try:
            return parse_topic_echo_string(self._ros_topic_once(NAVIGATION_STATUS_TOPIC))
        except Exception:
            return None

    def _latest_device_state_payload(self):
        bridge = getattr(self, 'device_state_bridge', None)
        if bridge is None:
            return None
        return bridge.latest_payload(max_age_sec=DEVICE_STATE_STALE_SEC)

    def _format_device_state_text(self, payload):
        if not isinstance(payload, dict):
            bridge = getattr(self, 'device_state_bridge', None)
            bridge_error = getattr(bridge, 'last_error', '') if bridge is not None else ''
            extra = f' (bridge: {bridge_error})' if bridge_error else ''
            return f'讲解状态: 等待 {DEVICE_STATE_TOPIC}{extra}'
        state = payload.get('state', 'IDLE')
        name = payload.get('current_exhibit_name') or payload.get('current_exhibit_id') or '无'
        can_start = '可开始' if payload.get('can_start_speaking') else '不可开始'
        pending = payload.get('pending_guide_confirmation') or '无'
        status = payload.get('guide_status_text') or '等待导览'
        return f'讲解状态: {state} / 展品: {name} / {can_start} / 确认: {pending} / {status}'

    def refresh_guide_device_state(self):
        self.guide_device_state_text.set(self._format_device_state_text(self._latest_device_state_payload()))

    def start_current_exhibit_speaking(self):
        payload = self._latest_device_state_payload()
        if not isinstance(payload, dict):
            self.set_status('尚未收到讲解状态，无法开始讲解；请确认 museum_guide 已启动')
            self.refresh_guide_device_state()
            return False
        state = str(payload.get('state') or 'IDLE')
        if not payload.get('can_start_speaking'):
            self.set_status(f'当前状态不能开始讲解: {state}，请等待机器人到达展品')
            self.refresh_guide_device_state()
            return False
        command = self._workspace_command(
            f"ros2 topic pub {shlex.quote(START_SPEAKING_TOPIC)} std_msgs/msg/String \"{{data: 'current_exhibit'}}\" --once"
        )
        try:
            completed = subprocess.run(
                ['bash', '-lc', command],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
        except Exception as exc:
            self.set_status(f'讲解命令发送失败: {exc}')
            return False
        if completed.returncode != 0:
            reason = completed.stderr.strip() or completed.stdout.strip() or 'ros2 topic pub failed'
            self.set_status(f'讲解命令发送失败: {reason}')
            return False
        self.set_status('已发送开始讲解命令: current_exhibit')
        self.refresh_guide_device_state()
        return True

    def _build_navigation_status_text(self):
        summary = self._latest_navigation_status_summary()
        if summary:
            return summary
        if not self._navigation_manager_available():
            return '导航状态: 导航管理未启动'
        bridge = getattr(self, 'navigation_status_bridge', None)
        bridge_error = getattr(bridge, 'last_error', '') if bridge is not None else ''
        if bridge_error:
            return f'导航状态: 等待状态发布... (bridge: {bridge_error})'
        return '导航状态: 等待状态发布...'

    def _call_trigger_service(self, service_name):
        command = self._workspace_command(
            f'ros2 service call {shlex.quote(service_name)} std_srvs/srv/Trigger "{{}}"'
        )
        completed = subprocess.run(
            ['bash', '-lc', command],
            capture_output=True,
            text=True,
            timeout=12,
            check=False,
        )
        if completed.returncode != 0:
            raise RuntimeError(completed.stderr.strip() or completed.stdout.strip() or f'failed to call {service_name}')
        return completed.stdout

    def _ros_action_registered(self, action_name):
        command = self._workspace_command('ros2 action list')
        try:
            completed = subprocess.run(
                ['bash', '-lc', command],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
        except Exception:
            return False
        if completed.returncode != 0:
            return False
        actions = {line.strip() for line in completed.stdout.splitlines() if line.strip()}
        normalized = action_name if action_name.startswith('/') else f'/{action_name}'
        return normalized in actions or normalized.lstrip('/') in actions

    def select_guide_exhibit(self, exhibit_id, name):
        self.guide_selected_exhibit_id.set(exhibit_id)
        self.guide_selected_exhibit_name.set(f'已选择展品: {name} ({exhibit_id})')
        self.set_status(f'已选择展品 {name}，请点击“前往”')

    def _guide_exhibit_name_for_id(self, exhibit_id):
        exhibit_text = str(exhibit_id).strip()
        if not exhibit_text:
            return ''
        for known_id, known_name in self.guide_exhibit_choices:
            if known_id == exhibit_text:
                return known_name
        return exhibit_text

    def _send_guide_navigation_request(self, exhibit_id, *, selected_name=None):
        exhibit_text = str(exhibit_id).strip()
        if not exhibit_text:
            self.set_status('展品编号为空，无法发送导航请求')
            return False
        if not self._ensure_navigation_manager_running():
            self.set_status('导航环境未启动，请先点击“启动导航环境”，并在 RViz 完成 2D Pose Estimate')
            return False
        command = self._workspace_command(
            f"ros2 topic pub /museum_navigation/go_to_exhibit std_msgs/msg/String \"{{data: '{exhibit_text}'}}\" --once"
        )
        result = self.navigation_manager_process.run_command(command, timeout_sec=12.0)
        if result != 0:
            self.set_status(f'展品导航请求发送失败，日志: {self.navigation_manager_process.log_path}')
            return False
        target_name = selected_name or self._guide_exhibit_name_for_id(exhibit_text)
        self.set_status(f'已发送展品导航请求: {target_name} ({exhibit_text})')
        self.refresh_navigation_status()
        return True

    def navigate_to_guide_exhibit(self, exhibit_id, name=None):
        target_name = name or self._guide_exhibit_name_for_id(exhibit_id)
        self.select_guide_exhibit(exhibit_id, target_name)
        return self._send_guide_navigation_request(exhibit_id, selected_name=target_name)

    def on_navigation_target_selected(self, _event=None):
        selected_label = self.navigation_target_text.get().strip()
        for shortcut in self.guide_exhibit_shortcuts:
            if shortcut['label'] != selected_label:
                continue
            self.select_guide_exhibit(shortcut['exhibit_id'], shortcut['name'])
            return True
        self.set_status(f'未识别的展品选项: {selected_label}')
        return False

    def prepare_mock_navigation_panel(self):
        self.start_navigation_manager_mock()
        if self._navigation_manager_available():
            self.set_status('Mock 导航流程已准备，可从下拉框选择展品 1 / 2 / 3')
            self.refresh_navigation_status()

    def prepare_nav2_navigation_panel(self):
        self.start_navigation_stack()
        self.start_navigation_manager_nav2()
        if self._navigation_manager_available():
            self.set_status('导航环境已启动，请先在 RViz 完成 2D Pose Estimate，再从下拉框选择展品 1 / 2 / 3')
            self.refresh_navigation_status()

    def start_navigation_environment(self):
        self.prepare_nav2_navigation_panel()

    def stop_navigation_environment(self):
        self.stop_navigation_manager()
        self.stop_navigation_stack()
        self.guide_selected_exhibit_id.set('')
        self.guide_selected_exhibit_name.set('未选择展品')
        self.navigation_target_text.set(NAVIGATION_TARGET_PLACEHOLDER)
        self.set_status('导航环境已结束：已发送导航管理和导航底座停止命令')
        self.refresh_navigation_status()

    def _start_navigation_manager_with_executor(self, executor_type):
        expected_node = f'/{self.navigation_manager_node_name}'
        if self.navigation_manager_process.running:
            self.guide_navigation_mode.set(f'导航执行器: {executor_type}')
            self.set_status('导航管理已在运行；如需切换 Mock/Nav2，请先点击“关闭导航管理”')
            self.refresh_navigation_status()
            return
        # Singleton cleanup: pkill any leftover museum_navigation_manager
        # process from a previous session. If pkill fails or times out,
        # surface a clear status and refuse to start a new manager.
        cleanup_ok, cleanup_msg = kill_stale_navigation_managers()
        if not cleanup_ok:
            self.guide_navigation_mode.set(f'导航执行器: 启动失败 ({executor_type})')
            self.set_status(f'导航管理启动失败: 旧进程清理 {cleanup_msg}，请手动检查后重试')
            return

        if self._navigation_manager_available():
            self.guide_navigation_mode.set(f'导航执行器: {executor_type}')
            self.set_status('导航管理已在运行；如需切换 Mock/Nav2，请先点击“关闭导航管理”')
            self.refresh_navigation_status()
            return

        command = self._workspace_command(
            f'exec ros2 launch museum_navigation_manager museum_navigation_manager.launch.py '
            f'executor_type:={executor_type} nav_share_dir:=auto '
            f'node_name:={self.navigation_manager_node_name}'
        )
        started = self.navigation_manager_process.start(command, startup_wait_sec=2.0)
        if started and self._wait_for_navigation_manager(
            self.navigation_manager_process,
            12.0,
            f'导航管理启动中，等待 {self.navigation_manager_node_name} 就绪...',
        ):
            self.guide_navigation_mode.set(f'导航执行器: {executor_type}')
            self.set_status(f'导航管理已启动，日志: {self.navigation_manager_process.log_path}')
            if executor_type == 'nav2' and not self._ros_action_registered('/navigate_to_pose'):
                self.set_status('导航管理已启动，但尚未检测到 /navigate_to_pose；请检查导航底座是否稳定')
            self.refresh_navigation_status()
        elif self.navigation_manager_process.running:
            self.set_status('导航管理已经在运行')
        else:
            reason = self.navigation_manager_process.last_error.splitlines()[-1] if self.navigation_manager_process.last_error else '请查看日志'
            self.set_status(f'导航管理启动失败: {reason}；日志: {self.navigation_manager_process.log_path}')

    def start_navigation_manager_mock(self):
        self._start_navigation_manager_with_executor('mock')

    def start_navigation_manager_nav2(self):
        self._start_navigation_manager_with_executor('nav2')

    def stop_navigation_manager(self):
        stopped = self.navigation_manager_process.stop()
        # Singleton cleanup: kill ANY museum_navigation_manager* process
        # (other sessions included) so duplicates cannot linger.
        kill_stale_navigation_managers()
        expected_node = f'/{self.navigation_manager_node_name}'
        self.guide_navigation_mode.set('导航执行器: 未启动')
        self.set_status('导航管理已关闭' if stopped or not self._navigation_manager_available() else '导航管理关闭命令已发送，请稍后重试')

    def start_navigation_stack(self):
        self._start_navigation_stack(enable_collision_monitor=False)

    def start_navigation_stack_with_avoidance(self):
        self._start_navigation_stack(enable_collision_monitor=True)

    def _start_navigation_stack(self, *, enable_collision_monitor):
        if enable_collision_monitor:
            command = self._workspace_command(
                'ENABLE_COLLISION_MONITOR=1 ./scripts/start_originbot_navigation.sh'
            )
            mode_text = '避障模式: 已启用'
            success_text = '导航底座(避障开)启动命令已完成，请在日志中确认 AMCL / Nav2 / collision_monitor 是否稳定'
            already_running_text = '导航底座已在运行；如需重启，请点击“结束导航进程”'
            failure_text = '导航底座(避障开)启动失败，请查看 log/originbot_navigation/navigation.log'
        else:
            command = self._workspace_command(
                'ENABLE_COLLISION_MONITOR=0 ./scripts/start_originbot_navigation.sh'
            )
            mode_text = '避障模式: 默认关闭'
            success_text = '导航底座(避障关)启动命令已完成，请在日志中确认 AMCL / Nav2 是否稳定'
            already_running_text = '导航底座已在运行；如需重启，请点击“结束导航进程”'
            failure_text = '导航底座(避障关)启动失败，请查看 log/originbot_navigation/navigation.log'
        result = self.navigation_manager_process.run_command(
            command,
            timeout_sec=25.0,
        )
        if result == 0:
            self.guide_avoidance_mode.set(mode_text)
            self.set_status(success_text)
        else:
            log_tail = self.navigation_manager_process.log_tail()
            if 'originbot navigation launch is already running' in log_tail:
                self.set_status(already_running_text)
            elif 'originbot navigation already appears to be running' in log_tail:
                self.set_status(already_running_text)
            else:
                self.set_status(failure_text)

    def stop_navigation_stack(self):
        result = self.navigation_manager_process.run_command(
            self._workspace_command('./scripts/stop_originbot_navigation.sh'),
            timeout_sec=20.0,
        )
        if result == 0:
            self.guide_avoidance_mode.set('避障模式: 未知（导航底座已停止）')
            self.set_status('导航底座已停止')
        else:
            self.set_status('导航底座停止命令失败，请查看导航日志')

    def _ensure_navigation_manager_running(self):
        """Return True only if the operator has already started the manager.

        This deliberately does NOT auto-start ``museum_navigation_manager``
        (mock or nav2). Guide actions like ``confirm_guide_navigation`` and
        ``start_exhibit_cruise`` would otherwise publish to
        ``/museum_navigation/go_to_exhibit`` against a mock executor that
        ack-succeeds without moving the robot, producing a misleading
        false-success path. The operator must explicitly start the navigation
        environment first.
        """
        return self._navigation_manager_available()

    def confirm_guide_navigation(self):
        exhibit_id = self.guide_selected_exhibit_id.get().strip()
        if not exhibit_id:
            self.set_status('请先从下拉框选择展品，再点击“前往”')
            return
        selected_name = self._guide_exhibit_name_for_id(exhibit_id)
        self._send_guide_navigation_request(exhibit_id, selected_name=selected_name)

    def refresh_navigation_status(self):
        self._guide_status_refresh_seq += 1
        refresh_seq = self._guide_status_refresh_seq
        self.guide_navigation_status.set('导航状态: 刷新中...')
        status_text = self._build_navigation_status_text()
        self._apply_navigation_status_refresh(refresh_seq, status_text)

    def _apply_navigation_status_refresh(self, refresh_seq, status_text):
        if refresh_seq != self._guide_status_refresh_seq:
            return
        self.guide_navigation_status.set(status_text)

    def start_exhibit_cruise(self):
        if not self._ensure_navigation_manager_running():
            self.set_status('导航环境未启动，请先点击“启动导航环境”，并在 RViz 完成 2D Pose Estimate')
            return
        try:
            self._call_trigger_service('/museum_navigation/start_cruise')
            self.set_status('已请求开始展品巡航')
            self.refresh_navigation_status()
        except Exception as exc:
            self.set_status(f'启动展品巡航失败: {exc}')

    def cancel_navigation(self):
        if not self._navigation_manager_available():
            self.set_status('导航管理未启动，无需取消')
            return
        try:
            self._call_trigger_service('/museum_navigation/cancel')
            self.set_status('已请求取消导航')
            self.refresh_navigation_status()
        except Exception as exc:
            self.set_status(f'取消导航失败: {exc}')

    def resume_exhibit_cruise(self):
        if not self._navigation_manager_available():
            self.set_status('导航管理未启动，无法继续巡航')
            return
        try:
            self._call_trigger_service('/museum_navigation/resume_cruise')
            self.set_status('已请求继续巡航')
            self.refresh_navigation_status()
        except Exception as exc:
            self.set_status(f'继续巡航失败: {exc}')

    def mock_navigation_arrive(self):
        if not self._navigation_manager_available():
            self.set_status('导航管理未启动，无法模拟到达')
            return
        try:
            self._call_trigger_service('/museum_navigation/mock_arrive')
            self.set_status('已触发模拟到达')
            self.refresh_navigation_status()
        except Exception as exc:
            self.set_status(f'模拟到达失败: {exc}')

    def mock_navigation_fail(self):
        if not self._navigation_manager_available():
            self.set_status('导航管理未启动，无法模拟失败')
            return
        try:
            self._call_trigger_service('/museum_navigation/mock_fail')
            self.set_status('已触发模拟失败')
            self.refresh_navigation_status()
        except Exception as exc:
            self.set_status(f'模拟失败触发失败: {exc}')

    def _refresh_closing_environment_status(self):
        if not hasattr(self, 'closing_environment_text'):
            return
        parts = []
        parts.append('网络摄像已开启' if self.network_camera_process.running else '网络摄像未开启')
        parts.append('语音播报已开启' if self.tts_process.running else '语音播报未开启')
        self.closing_environment_text.set(f'环境状态: {"，".join(parts)}')

    def _display_command(self, command):
        display = shlex.quote(os.environ.get('DISPLAY', ':0'))
        xauthority = shlex.quote(os.environ.get('XAUTHORITY', '/home/sunrise/.Xauthority'))
        return f'export DISPLAY={display} XAUTHORITY={xauthority} && {command}'

    def _sudo_command(self, command, preserve_display=True):
        env_parts = []
        if preserve_display:
            env_parts.append(f'DISPLAY={shlex.quote(os.environ.get("DISPLAY", ":0"))}')
            env_parts.append(f'XAUTHORITY={shlex.quote(os.environ.get("XAUTHORITY", "/home/sunrise/.Xauthority"))}')
        env_prefix = ' '.join(env_parts)
        if env_prefix:
            return f'exec sudo -n env {env_prefix} bash -lc {shlex.quote(command)}'
        return f'exec sudo -n bash -lc {shlex.quote(command)}'

    def _terminal_launcher_command(self, title, inner_command):
        return self._display_command(
            f'exec x-terminal-emulator -T {shlex.quote(title)} -e bash -lc {shlex.quote(inner_command)}'
        )

    def _ros_node_registered(self, node_name):
        command = self._workspace_command('ros2 node list --no-daemon')
        try:
            completed = subprocess.run(
                ['bash', '-lc', command],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
        except Exception:
            return False
        if completed.returncode != 0:
            return False
        nodes = {line.strip() for line in completed.stdout.splitlines() if line.strip()}
        normalized = node_name if node_name.startswith('/') else f'/{node_name}'
        return normalized in nodes or normalized.lstrip('/') in nodes

    def _ros_topic_endpoint_count(self, topic_name, endpoint_label):
        bridge = getattr(self, 'navigation_status_bridge', None)
        if bridge is not None:
            if endpoint_label == 'Publisher count':
                return bridge.publisher_count(topic_name)
            if endpoint_label == 'Subscription count':
                return bridge.subscriber_count(topic_name)
        command = self._workspace_command(f'ros2 topic info {shlex.quote(topic_name)} -v')
        try:
            completed = subprocess.run(
                ['bash', '-lc', command],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
        except Exception:
            return 0
        if completed.returncode != 0:
            return 0

        match = re.search(rf'{endpoint_label}:\s*(\d+)', completed.stdout)
        if not match:
            return 0
        try:
            return int(match.group(1))
        except ValueError:
            return 0

    def _navigation_manager_available(self):
        if self.navigation_manager_process.running:
            return True
        return (
            self._ros_topic_endpoint_count(NAVIGATION_STATUS_TOPIC, 'Publisher count') > 0
            and self._ros_topic_endpoint_count(NAVIGATION_GOAL_TOPIC, 'Subscription count') > 0
        )

    def _wait_for_navigation_manager(self, process_handle, timeout_sec, status_text):
        deadline = time.monotonic() + timeout_sec
        self.set_status(status_text)
        self.root.update_idletasks()
        while time.monotonic() < deadline:
            if not process_handle.running:
                return False
            if self._navigation_manager_available():
                return True
            time.sleep(1.0)
            self.root.update_idletasks()
        return process_handle.running and self._navigation_manager_available()

    def _wait_for_ros_node(self, process_handle, node_name, timeout_sec, status_text):
        deadline = time.monotonic() + timeout_sec
        self.set_status(status_text)
        self.root.update_idletasks()
        while time.monotonic() < deadline:
            if not process_handle.running:
                return False
            if self._ros_node_registered(node_name):
                return True
            time.sleep(1.0)
            self.root.update_idletasks()
        return process_handle.running and self._ros_node_registered(node_name)

    def safe_chassis(self, action, success_text):
        try:
            action()
            if self.chassis.port:
                self.serial_text.set(f'串口: {self.chassis.port}')
            self.set_status(success_text)
        except Exception as exc:
            self.set_status(f'底盘命令失败: {exc}')

    def current_rgb(self):
        return scale_rgb((self.red.get(), self.green.get(), self.blue.get()), self.brightness.get())

    def send_light_mode(self, mode):
        self.light_mode = mode
        rgb = self.current_rgb()
        self.safe_chassis(
            lambda: self.chassis.set_rgb(mode, self.effect_speed, self.effect_period, rgb),
            f'灯光模式: {LIGHT_MODES[mode]} RGB={rgb}',
        )

    def apply_color(self, rgb):
        self.red.set(rgb[0])
        self.green.set(rgb[1])
        self.blue.set(rgb[2])
        self.send_light_mode(self.light_mode)

    def on_brightness_changed(self, value):
        self.brightness.set(round(float(value)))
        self.set_status(f'亮度 {self.brightness.get()}')

    def save_light(self):
        self.safe_chassis(self.chassis.save_rgb, '当前灯效已保存')

    def light_off(self):
        self.safe_chassis(lambda: self.chassis.set_rgb(1, self.effect_speed, self.effect_period, (0, 0, 0)), '灯带已关闭')

    def toggle_buzzer(self):
        self.buzzer_on = not self.buzzer_on
        self.safe_chassis(lambda: self.chassis.set_buzzer(self.buzzer_on), '蜂鸣器已开启' if self.buzzer_on else '蜂鸣器已关闭')

    def start_voice_tts(self):
        result = self._start_voice_tts_result()
        self.set_status(result['message'])
        self._refresh_closing_environment_status()

    def _start_voice_tts_result(self):
        command = self._workspace_command(
            'robot_audio_apply && '
            'exec ros2 run matcha_tts matcha_tts --ros-args -p playback_device:=$PLAYBACK_DEVICE -p speed:=1.12'
        )
        started = self.tts_process.start(command, startup_wait_sec=2.0)
        if started and self._wait_for_ros_node(
            self.tts_process,
            TTS_NODE_NAME,
            TTS_NODE_STARTUP_TIMEOUT_SEC,
            '语音播报启动中，等待 matcha_tts 节点注册（首次可能需要 20~30 秒）...',
        ):
            return {
                'state': 'started',
                'message': f'语音播报已启动，节点: {TTS_NODE_NAME}，日志: {self.tts_process.log_path}',
            }
        elif started and self.tts_process.running:
            tail = self.tts_process.log_tail(280)
            detail = f' 日志: {tail}' if tail else ''
            return {
                'state': 'not_ready',
                'message': f'语音播报进程已启动，但未检测到节点 {TTS_NODE_NAME}。请查看日志: {self.tts_process.log_path}.{detail}',
            }
        elif self.tts_process.running:
            return {
                'state': 'already_running',
                'message': '语音播报已经在运行',
            }
        else:
            return {
                'state': 'failed',
                'message': f'语音播报启动失败，日志: {self.tts_process.log_path}',
            }

    def stop_voice_tts(self):
        result = self._stop_voice_tts_result()
        self.set_status(result['message'])
        self._refresh_closing_environment_status()

    def _stop_voice_tts_result(self):
        stopped = self.tts_process.stop()
        return {
            'state': 'stopped' if stopped else 'not_running',
            'message': '语音播报已关闭' if stopped else '语音播报未在运行',
        }

    def start_asr(self):
        command = (
            'cd /root/robot_ws && source envs.sh && '
            'exec ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py '
            'micphone_name:=$ASR_DEVICE asr_pub_topic_name:=/asr_text'
        )
        started = self.asr_process.start(command, startup_wait_sec=2.0)
        if started:
            self.set_status(f'语音识别已启动，日志: {self.asr_process.log_path}')
        elif self.asr_process.running:
            self.set_status('语音识别已经在运行')
        else:
            self.set_status(f'语音识别启动失败，日志: {self.asr_process.log_path}')

    def stop_asr(self):
        stopped = self.asr_process.stop()
        self.set_status('语音识别已关闭' if stopped else '语音识别未由面板启动')

    def start_network_camera(self):
        result = self._start_network_camera_result()
        self.set_status(result['message'])
        self._refresh_closing_environment_status()

    def _start_network_camera_result(self):
        command = (
            'cd /root/robot_ws && source envs.sh && '
            'ros2 launch hobot_usb_cam hobot_usb_cam.launch.py '
            'usb_video_device:=/dev/video0 usb_image_width:=800 usb_image_height:=600 '
            'usb_pixel_format:=mjpeg usb_zero_copy:=False & '
            'ros2 launch hobot_codec hobot_codec_decode.launch.py '
            'codec_in_mode:=ros codec_out_mode:=shared_mem codec_sub_topic:=/image codec_pub_topic:=/hbmem_img & '
            'ros2 run mono2d_body_detection mono2d_body_detection --ros-args '
            '-p model_file_name:=/opt/tros/humble/lib/mono2d_body_detection/config/multitask_body_head_face_hand_kps_960x544.hbm '
            '-p model_type:=0 -p ai_msg_pub_topic_name:=/hobot_mono2d_body_detection & '
            'exec ros2 launch websocket websocket.launch.py websocket_image_topic:=/image '
            'websocket_image_type:=mjpeg websocket_smart_topic:=/hobot_mono2d_body_detection '
            'websocket_channel:=0'
        )
        started = self.network_camera_process.start(command, startup_wait_sec=3.0)
        if started:
            return {
                'state': 'started',
                'message': f'网络摄像已启动，访问 {self._web_url(8000)}，带人体识别效果；日志: {self.network_camera_process.log_path}',
            }
        elif self.network_camera_process.running:
            return {
                'state': 'already_running',
                'message': f'网络摄像已经在运行，访问 {self._web_url(8000)}',
            }
        else:
            return {
                'state': 'failed',
                'message': f'网络摄像启动失败，日志: {self.network_camera_process.log_path}',
            }

    def stop_network_camera(self):
        result = self._stop_network_camera_result()
        self.set_status(result['message'])
        self._refresh_closing_environment_status()

    def _stop_network_camera_result(self):
        stopped = self.network_camera_process.stop()
        return {
            'state': 'stopped' if stopped else 'not_running',
            'message': '网络摄像已关闭' if stopped else '网络摄像未在运行',
        }

    def start_closing_environment(self):
        results = [self._start_network_camera_result(), self._start_voice_tts_result()]
        status_groups = {
            'started': [],
            'already_running': [],
            'not_ready': [],
            'failed': [],
        }
        for name, result in zip(('网络摄像', '语音播报'), results):
            status_groups[result['state']].append((name, result['message']))

        summary = []
        if status_groups['started']:
            summary.append(f'已启动: {"、".join(name for name, _ in status_groups["started"])}')
        if status_groups['already_running']:
            summary.append(f'已在运行: {"、".join(name for name, _ in status_groups["already_running"])}')
        if status_groups['not_ready']:
            summary.append('未完全就绪: ' + '；'.join(message for _, message in status_groups['not_ready']))
        if status_groups['failed']:
            summary.append('启动失败: ' + '；'.join(message for _, message in status_groups['failed']))
        if not summary:
            summary.append('清馆环境未发生变化')
        self._refresh_closing_environment_status()
        self.set_status('；'.join(summary))

    def stop_closing_environment(self):
        results = [self._stop_voice_tts_result(), self._stop_network_camera_result()]
        status_groups = {
            'stopped': [],
            'not_running': [],
        }
        for name, result in zip(('语音播报', '网络摄像'), results):
            status_groups[result['state']].append(name)

        summary = []
        if status_groups['stopped']:
            summary.append(f'已关闭: {"、".join(status_groups["stopped"])}')
        if status_groups['not_running']:
            summary.append(f'未在运行: {"、".join(status_groups["not_running"])}')
        if not summary:
            summary.append('清馆环境已关闭')
        self._refresh_closing_environment_status()
        self.set_status('；'.join(summary))

    def start_annotation(self):
        command = self._display_command(
            self._sudo_command(
                self._workspace_command('exec ros2 run museum_pointing_selector_gui museum_annotator_gui')
            )
        )
        started = self.annotation_process.start(command, startup_wait_sec=2.0)
        if started:
            self.set_status(f'展品标注界面已启动，日志: {self.annotation_process.log_path}')
        elif self.annotation_process.running:
            self.set_status('展品标注界面已经在运行')
        else:
            reason = self.annotation_process.last_error.splitlines()[-1] if self.annotation_process.last_error else '请查看日志'
            self.set_status(f'展品标注界面启动失败: {reason}；日志: {self.annotation_process.log_path}')

    def stop_annotation(self):
        stopped = self.annotation_process.stop()
        self.set_status('展品标注界面已关闭' if stopped else '展品标注界面未由面板启动')

    def start_mapping_terminal(self):
        inner_command = self._sudo_command(
            self._workspace_command('./scripts/start_originbot_mapping.sh')
        )
        command = self._terminal_launcher_command('originbot-mapping', inner_command)
        started = self.mapping_terminal_process.start(command, startup_wait_sec=2.0)
        if started:
            self.set_status(f'建图终端已打开，日志: {self.mapping_terminal_process.log_path}')
        elif self.mapping_terminal_process.running:
            self.set_status('建图终端已经在运行')
        else:
            reason = self.mapping_terminal_process.last_error.splitlines()[-1] if self.mapping_terminal_process.last_error else '请查看日志'
            self.set_status(f'建图终端启动失败: {reason}；日志: {self.mapping_terminal_process.log_path}')

    def stop_mapping_terminal(self):
        self.mapping_terminal_process.run_command(
            self._workspace_command('./scripts/stop_originbot_mapping.sh'),
            timeout_sec=20.0,
        )
        stopped = self.mapping_terminal_process.stop()
        self.set_status('建图流程已停止' if stopped else '已发送建图停止命令')

    def start_serial_keyboard(self):
        inner_command = self._sudo_command(
            'cd /root/robot_ws && python3 scripts_py/chassis_keyboard_control.py --port /dev/ttyACM0',
            preserve_display=False,
        )
        command = self._terminal_launcher_command('chassis-keyboard', inner_command)
        started = self.serial_keyboard_process.start(command, startup_wait_sec=2.0)
        if started:
            self.set_status(f'串口键盘工具已打开，日志: {self.serial_keyboard_process.log_path}')
        elif self.serial_keyboard_process.running:
            self.set_status('串口键盘工具已经在运行')
        else:
            reason = self.serial_keyboard_process.last_error.splitlines()[-1] if self.serial_keyboard_process.last_error else '请查看日志'
            self.set_status(f'串口键盘工具启动失败: {reason}；日志: {self.serial_keyboard_process.log_path}')

    def stop_serial_keyboard(self):
        stopped = self.serial_keyboard_process.stop()
        self.set_status('串口键盘工具已关闭' if stopped else '串口键盘工具未由面板启动')

    def _web_url(self, port):
        import subprocess
        try:
            output = subprocess.check_output(['hostname', '-I'], text=True, timeout=2)
            ip = output.split()[0]
        except Exception:
            ip = 'localhost'
        return f'http://{ip}:{port}'

    def low_speed_forward(self):
        if not self.motion_enabled.get():
            self.set_status('未开启运动许可，低速前进被拦截')
            return
        self.safe_chassis(lambda: self.chassis.set_speed(DriveState(vx_m_s=0.05)), '已发送低速前进')

    def stop_motion(self):
        self.safe_chassis(self.chassis.stop, '已发送停止')

    def start_closing_mode(self):
        if self.closing_mode_process.running:
            self.set_status('清馆模式已经在运行')
            return
        with contextlib.suppress(Exception):
            self.chassis.close()
            self.serial_text.set('串口: 已释放给清馆模式')
        self.cleanup_stale_closing_mode()
        command = 'cd /root/robot_ws && source envs.sh && ros2 launch closing_mode closing_mode.launch.py'
        started = self.closing_mode_process.start(command)
        if started:
            service_command = (
                "cd /root/robot_ws && source envs.sh && "
                "timeout 15 bash -lc 'until ros2 service type /closing_mode_node/start >/dev/null 2>&1; "
                "do sleep 0.2; done; "
                "ros2 service call /closing_mode_node/start std_srvs/srv/Trigger \"{}\"'"
            )
            service_result = self.closing_mode_process.run_command(service_command, timeout_sec=20.0)
            if service_result == 0:
                self.closing_state.set('当前状态: 运行中')
                self.closing_progress_text.set('路线进度: 0%')
                self.set_status(f'清馆模式已启动，日志: {self.closing_mode_process.log_path}')
            else:
                self.closing_state.set('当前状态: 启动服务失败')
                reason = self.closing_mode_process.log_tail().splitlines()[-1] if self.closing_mode_process.log_tail() else '请查看日志'
                self.closing_mode_process.stop()
                self.set_status(f'清馆启动服务失败: {reason}；日志: {self.closing_mode_process.log_path}')
        elif self.closing_mode_process.running:
            self.set_status('清馆模式已经在运行')
        else:
            self.closing_state.set('当前状态: 启动失败')
            reason = self.closing_mode_process.last_error.splitlines()[-1] if self.closing_mode_process.last_error else '请查看日志'
            self.set_status(f'清馆启动失败: {reason}；日志: {self.closing_mode_process.log_path}')

    def cleanup_stale_closing_mode(self):
        patterns = (
            'closing_mode.launch.py',
            '/closing_mode/closing_mode_node',
        )
        for signal_name in ('TERM', 'KILL'):
            for pattern in patterns:
                with contextlib.suppress(Exception):
                    subprocess.run(
                        ['pkill', f'-{signal_name}', '-f', pattern],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=2,
                        check=False,
                    )
            time.sleep(0.3)

    def stop_closing_mode(self):
        if self.closing_mode_process.running:
            self.closing_mode_process.run_command(
                'cd /root/robot_ws && source envs.sh && '
                'ros2 service call /closing_mode_node/stop std_srvs/srv/Trigger "{}"'
            )
        stopped = self.closing_mode_process.stop()
        self.closing_state.set('当前状态: 已停止')
        if stopped:
            self.set_status('清馆模式已停止')
        else:
            self.set_status('清馆模式未由面板启动')

    def emergency_stop(self):
        with contextlib.suppress(Exception):
            self.closing_mode_process.stop()
        with contextlib.suppress(Exception):
            self.tts_process.stop()
        with contextlib.suppress(Exception):
            self.asr_process.stop()
        with contextlib.suppress(Exception):
            self.network_camera_process.stop()
        with contextlib.suppress(Exception):
            self.annotation_process.stop()
        with contextlib.suppress(Exception):
            self.debug_status_process.stop()
        with contextlib.suppress(Exception):
            self.navigation_manager_process.stop()
        with contextlib.suppress(Exception):
            self.mapping_terminal_process.run_command(
                self._workspace_command('./scripts/stop_originbot_mapping.sh'),
                timeout_sec=20.0,
            )
        with contextlib.suppress(Exception):
            self.mapping_terminal_process.stop()
        with contextlib.suppress(Exception):
            self.serial_keyboard_process.stop()
        with contextlib.suppress(Exception):
            self.chassis.set_buzzer(False)
        with contextlib.suppress(Exception):
            self.chassis.stop()
        self.buzzer_on = False
        self.set_status('急停完成: 清馆/标注/导航管理/建图/键盘/语音识别/语音播报/网络摄像停止、蜂鸣器关闭、底盘零速')

    def quit_app(self):
        self.emergency_stop()
        self.debug_status_bridge.shutdown()
        self.device_state_bridge.shutdown()
        self.navigation_status_bridge.shutdown()
        self.asr_bridge.shutdown()
        self.tts_bridge.shutdown()
        self.chassis.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def parse_args():
    parser = argparse.ArgumentParser(description='Robot touchscreen control panel')
    parser.add_argument('--port', help='serial port for STM32 chassis commands')
    parser.add_argument('--baudrate', type=int, default=BAUDRATE)
    parser.add_argument('--fullscreen', action='store_true')
    parser.add_argument('--geometry', default='1024x600')
    return parser.parse_args()


def main():
    args = parse_args()
    if not os.environ.get('DISPLAY'):
        print(
            'robot_touch_panel requires a graphical desktop. '
            'Run from the RDK X5 desktop, or use: '
            'DISPLAY=:0 XAUTHORITY=/home/sunrise/.Xauthority '
            'ros2 run robot_touch_panel touch_panel',
            file=sys.stderr,
        )
        return 1
    app = TouchPanelApp(args)
    app.run()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
