#!/usr/bin/env python3
"""
museum_ui_node — ROS2 节点，管理当前展品状态并内嵌 HTTP 服务器。
Chromium Kiosk 通过 HTTP 轮询展品状态。
"""
import json
import os
import re
import signal
import subprocess
import threading
from datetime import datetime
from http import HTTPStatus
from http.server import HTTPServer, SimpleHTTPRequestHandler
from pathlib import Path
from typing import Any, Dict, Mapping, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Bool
from std_msgs.msg import String


class ExhibitState:
    __slots__ = ('exhibit_id', 'name', 'era', 'location', 'dimensions',
                  'material', 'description', 'image')

    def __init__(self, exhibit_id: str, data: Mapping[str, Any]):
        self.exhibit_id = exhibit_id
        self.name = data.get('name', '')
        self.era = data.get('era', '')
        self.location = data.get('location', '')
        self.dimensions = data.get('dimensions', '')
        self.material = data.get('material', '')
        self.description = data.get('description', '')
        self.image = data.get('image', None)

    def to_dict(self) -> Dict[str, Any]:
        return {
            'exhibit_id': self.exhibit_id,
            'name': self.name,
            'era': self.era,
            'location': self.location,
            'dimensions': self.dimensions,
            'material': self.material,
            'description': self.description,
            'image': self.image,
        }

    def to_catalog_dict(self) -> Dict[str, Any]:
        return {
            'exhibit_id': self.exhibit_id,
            'name': self.name,
            'era': self.era,
            'location': self.location,
            'image': self.image,
        }


class MuseumUIHandler(SimpleHTTPRequestHandler):
    node_ref: Optional['MuseumUINode'] = None
    pages_dir: str = ''

    def log_message(self, format, *args):
        pass

    def do_POST(self):
        if self.path == '/api/select-exhibit' and self.node_ref is not None:
            content_length = int(self.headers.get('Content-Length') or 0)
            raw_body = self.rfile.read(content_length) if content_length > 0 else b''
            status, payload = self.node_ref.handle_select_exhibit_request(raw_body)
            self._send_json(status, payload)
            return

        if self.path == '/api/start-speaking' and self.node_ref is not None:
            content_length = int(self.headers.get('Content-Length') or 0)
            raw_body = self.rfile.read(content_length) if content_length > 0 else b''
            status, payload = self.node_ref.handle_start_speaking_request(raw_body)
            self._send_json(status, payload)
            return

        if self.path == '/api/end-speaking' and self.node_ref is not None:
            content_length = int(self.headers.get('Content-Length') or 0)
            raw_body = self.rfile.read(content_length) if content_length > 0 else b''
            status, payload = self.node_ref.handle_end_speaking_request(raw_body)
            self._send_json(status, payload)
            return

        if self.path == '/api/reset' and self.node_ref is not None:
            # Clear current exhibit state, go back to welcome screen
            old = self.node_ref.current_exhibit.exhibit_id if self.node_ref.current_exhibit else None
            self.node_ref.current_exhibit = None
            self.node_ref.get_logger().info(f'State reset (was: {old})')
            self._send_json(HTTPStatus.OK, {'ok': True, 'previous': old})
            return

        if self.path == '/api/exit' and self.node_ref is not None:
            # Also reset state when exiting kiosk
            self.node_ref.current_exhibit = None
            killed = False
            messages = []
            try:
                # 1. Kill via pidfile (chromium started by touch panel's _systemctl)
                PIDFILE = '/tmp/museum-kiosk.pid'
                if os.path.exists(PIDFILE):
                    with open(PIDFILE) as pf:
                        pid = int(pf.read().strip())
                    try:
                        os.kill(pid, signal.SIGTERM)
                        messages.append(f'killed PID {pid} via pidfile')
                        killed = True
                    except OSError as exc:
                        messages.append(f'pidfile kill failed: {exc}')
                    os.remove(PIDFILE)
                else:
                    messages.append('no pidfile found')
                # 2. Fallback: pkill chromium (belt and suspenders)
                result = subprocess.run(
                    ['pkill', '-f', 'chromium'],
                    capture_output=True, text=True, timeout=5)
                if result.returncode == 0:
                    messages.append('pkill chromium succeeded')
                    killed = True
                elif not killed:
                    messages.append(f'pkill failed (exit={result.returncode})')
                ok = killed
            except Exception as exc:
                messages.append(f'exception: {exc}')
                ok = False
            self._send_json(
                HTTPStatus.OK if ok else HTTPStatus.INTERNAL_SERVER_ERROR,
                {'ok': ok, 'message': '; '.join(messages)},
            )
            return
        self.send_error(405, 'Method not allowed')

    def do_GET(self):
        if self.path == '/api/state' and self.node_ref is not None:
            self._send_json(HTTPStatus.OK, self.node_ref.get_api_state())
            return

        if self.path == '/api/health' and self.node_ref is not None:
            self._send_json(HTTPStatus.OK, self.node_ref.get_health_state())
            return

        if self.path == '/' or self.path == '/index.html':
            self.path = '/index.html'
        elif self.path == '/health':
            self.path = '/health.html'

        # Serve from pages_dir
        file_path = Path(self.pages_dir) / self.path.lstrip('/')
        if file_path.is_file() and not file_path.is_relative_to(Path(self.pages_dir)):
            self.send_error(403, 'Forbidden')
            return
        if file_path.is_file():
            content_type = {
                '.html': 'text/html; charset=utf-8',
                '.css': 'text/css; charset=utf-8',
                '.js': 'application/javascript; charset=utf-8',
                '.glb': 'model/gltf-binary',
                '.json': 'application/json; charset=utf-8',
                '.svg': 'image/svg+xml',
                '.png': 'image/png',
                '.jpg': 'image/jpeg',
            }.get(file_path.suffix, 'application/octet-stream')
            body = file_path.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_error(404, f'{self.path} not found')

    def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(int(status))
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        self.wfile.write(body)


class MuseumUINode(Node):
    def __init__(self):
        super().__init__('museum_ui')

        self.declare_parameter('arrival_event_topic', '/museum_navigation/arrival_event')
        self.declare_parameter('http_port', 8765)
        self.declare_parameter('navigation_status_topic', '/museum_navigation/status_summary')
        self.declare_parameter('ui_select_exhibit_topic', '/museum_guide/ui_select_exhibit')
        self.declare_parameter('tts_busy_topic', '/museum_guide/tts_busy')
        self.declare_parameter('device_state_topic', '/museum_guide/device_state')
        self.declare_parameter('start_speaking_topic', '/museum_guide/start_speaking')
        self.declare_parameter('end_speaking_topic', '/museum_guide/end_speaking')
        self.declare_parameter(
            'health_expected_nodes',
            [
                'museum_ui',
                'museum_guide',
                'museum_navigation_manager',
                'amcl_global_localizer',
                'planner_server',
                'controller_server',
                'bt_navigator',
            ],
        )

        self.arrival_event_topic = str(self.get_parameter('arrival_event_topic').value)
        self.http_port = int(self.get_parameter('http_port').value)
        self.navigation_status_topic = str(
            self.get_parameter('navigation_status_topic').value)
        self.ui_select_exhibit_topic = str(self.get_parameter('ui_select_exhibit_topic').value)
        self.tts_busy_topic = str(self.get_parameter('tts_busy_topic').value)
        self.device_state_topic = str(self.get_parameter('device_state_topic').value)
        self.start_speaking_topic = str(self.get_parameter('start_speaking_topic').value)
        self.end_speaking_topic = str(self.get_parameter('end_speaking_topic').value)
        self.health_expected_nodes = [
            str(name)
            for name in self.get_parameter('health_expected_nodes').value
        ]

        self.exhibits: Dict[str, ExhibitState] = self.load_exhibits()
        self.exhibit_order = list(self.exhibits.keys())
        self.alias_map: Dict[str, str] = self.build_alias_map()

        self._current_exhibit: Optional[ExhibitState] = None
        self._lock = threading.Lock()
        self._navigation_summary = '等待导航状态'
        self._tts_busy = False
        self._last_exhibit_event = ''
        self._last_exhibit_event_at = ''
        self._navigation_summary_at = ''
        self._tts_busy_at = ''
        self._device_state: Dict[str, Any] = self.default_device_state()
        self._device_state_at = ''

        self.arrival_event_sub = self.create_subscription(
            String,
            self.arrival_event_topic,
            self.on_arrival_event,
            10,
        )
        self.navigation_status_sub = self.create_subscription(
            String,
            self.navigation_status_topic,
            self.on_navigation_status,
            10,
        )
        self.ui_select_exhibit_pub = self.create_publisher(
            String,
            self.ui_select_exhibit_topic,
            10,
        )
        self.tts_busy_sub = self.create_subscription(
            Bool,
            self.tts_busy_topic,
            self.on_tts_busy,
            10,
        )
        self.device_state_sub = self.create_subscription(
            String,
            self.device_state_topic,
            self.on_device_state,
            10,
        )
        self.start_speaking_pub = self.create_publisher(
            String,
            self.start_speaking_topic,
            10,
        )
        self.end_speaking_pub = self.create_publisher(
            String,
            self.end_speaking_topic,
            10,
        )

        self.http_thread = threading.Thread(target=self.run_http, daemon=True)
        self.http_thread.start()

        self.get_logger().info(
            f'museum_ui started: arrival_event={self.arrival_event_topic}, '
            f'http=:{self.http_port}, '
            f'exhibits={len(self.exhibits)}, '
            f'nav_status={self.navigation_status_topic}, '
            f'ui_select_exhibit={self.ui_select_exhibit_topic}, '
            f'tts_busy={self.tts_busy_topic}, '
            f'device_state={self.device_state_topic}, '
            f'start_speaking={self.start_speaking_topic}, '
            f'end_speaking={self.end_speaking_topic}'
        )

    @staticmethod
    def default_device_state() -> Dict[str, Any]:
        return {
            'state': 'IDLE',
            'navigation_phase': 'IDLE',
            'current_exhibit_id': None,
            'current_exhibit_name': None,
            'navigation_target_exhibit_id': None,
            'can_start_speaking': False,
            'gesture_enabled': False,
            'dialog_active': False,
            'pending_guide_confirmation': None,
            'guide_session_active': False,
            'reason': None,
            'last_prompt_kind': 'idle',
            'guide_status_text': '等待导览',
        }

    def load_exhibits(self) -> Dict[str, ExhibitState]:
        exhibits: Dict[str, ExhibitState] = {}
        try:
            package_share = Path(get_package_share_directory('museum_ui'))
            config_path = package_share / 'config' / 'museum_ui.yaml'
            with open(config_path, 'r', encoding='utf-8') as f:
                config = yaml.safe_load(f)
            exhibits_data = config.get('museum_ui', {}).get('ros__parameters', {}).get('exhibits', {})
            if isinstance(exhibits_data, dict):
                for exhibit_id, exhibit_data in exhibits_data.items():
                    exhibits[exhibit_id] = ExhibitState(exhibit_id, exhibit_data)
        except Exception as exc:
            self.get_logger().warn(f'Failed to load exhibits from config: {exc}')
        return exhibits

    def build_alias_map(self) -> Dict[str, str]:
        alias_map: Dict[str, str] = {}
        for exhibit_id in self.exhibits:
            alias_map[exhibit_id] = exhibit_id
            if exhibit_id == 'exhibit_001':
                alias_map['yuewang_goujian_sword'] = exhibit_id
        return alias_map

    @property
    def current_exhibit(self) -> Optional[ExhibitState]:
        with self._lock:
            return self._current_exhibit

    @current_exhibit.setter
    def current_exhibit(self, val: Optional[ExhibitState]) -> None:
        with self._lock:
            self._current_exhibit = val

    def on_arrival_event(self, msg: String) -> None:
        payload = msg.data.strip()
        if not payload:
            return
        try:
            parsed = json.loads(payload)
        except json.JSONDecodeError:
            parsed = {}
        exhibit_id = str(parsed.get('exhibit_id') or '').strip() or payload
        exhibit = self.exhibits.get(exhibit_id)
        if exhibit is None:
            return
        self.current_exhibit = exhibit
        self._last_exhibit_event = f'ARRIVAL:{exhibit_id}'
        self._last_exhibit_event_at = self.now_iso()
        self.get_logger().info(f'Arrival event switched to exhibit: {exhibit.name} ({exhibit_id})')

    def on_navigation_status(self, msg: String) -> None:
        self._navigation_summary = msg.data.strip() or '导航状态为空'
        self._navigation_summary_at = self.now_iso()

    def on_tts_busy(self, msg: Bool) -> None:
        self._tts_busy = bool(msg.data)
        self._tts_busy_at = self.now_iso()

    def on_device_state(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            return
        try:
            payload = json.loads(text)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Failed to parse device state JSON: {text[:120]}')
            return
        if not isinstance(payload, dict):
            return
        with self._lock:
            self._device_state = {**self.default_device_state(), **payload}
            self._device_state_at = self.now_iso()
            device_state = str(self._device_state.get('state') or 'IDLE')
            exhibit_id = str(payload.get('current_exhibit_id') or '').strip()
            exhibit = self.exhibits.get(exhibit_id)
            if exhibit is not None and device_state in {'ARRIVED', 'SPEAKING'}:
                self._current_exhibit = exhibit
            elif not exhibit_id or device_state == 'MOVING':
                self._current_exhibit = None

    def resolve_exhibit_id(self, payload: str) -> Optional[str]:
        if payload in self.alias_map:
            return self.alias_map[payload]
        for alias, exhibit_id in self.alias_map.items():
            if payload.lower() == alias.lower():
                return exhibit_id
        return None

    def now_iso(self) -> str:
        return datetime.now().isoformat(timespec='seconds')

    def get_api_state(self) -> Dict[str, Any]:
        with self._lock:
            exhibit = self._current_exhibit
            device_state = dict(self._device_state)
            device_state_at = self._device_state_at
        state_name = str(device_state.get('state') or 'IDLE')
        visible_exhibit = exhibit if state_name in {'ARRIVED', 'SPEAKING'} else None
        payload = visible_exhibit.to_dict() if visible_exhibit else {'exhibit_id': None}
        payload.update(
            {
                'device_state': state_name,
                'navigation_phase': device_state.get('navigation_phase', 'IDLE'),
                'current_exhibit_id': device_state.get('current_exhibit_id'),
                'current_exhibit_name': device_state.get('current_exhibit_name'),
                'navigation_target_exhibit_id': device_state.get('navigation_target_exhibit_id'),
                'can_start_speaking': bool(device_state.get('can_start_speaking')),
                'gesture_enabled': bool(device_state.get('gesture_enabled')),
                'dialog_active': bool(device_state.get('dialog_active')),
                'pending_guide_confirmation': device_state.get('pending_guide_confirmation'),
                'guide_session_active': bool(device_state.get('guide_session_active')),
                'reason': device_state.get('reason'),
                'last_prompt_kind': device_state.get('last_prompt_kind', 'idle'),
                'guide_status_text': device_state.get('guide_status_text') or '等待导览',
                'device_state_updated_at': device_state_at,
                'navigation_summary': self._navigation_summary,
                'tts_busy': self._tts_busy,
                'catalog': self.catalog_payload(),
            }
        )
        return payload

    def catalog_payload(self) -> list[Dict[str, Any]]:
        return [
            self.exhibits[exhibit_id].to_catalog_dict()
            for exhibit_id in self.exhibit_order
            if exhibit_id in self.exhibits
        ]

    def handle_select_exhibit_request(self, raw_body: bytes) -> tuple[int, Dict[str, Any]]:
        try:
            parsed = json.loads(raw_body.decode('utf-8')) if raw_body else None
        except (UnicodeDecodeError, json.JSONDecodeError):
            parsed = None
        if not isinstance(parsed, dict):
            return HTTPStatus.BAD_REQUEST, {'ok': False, 'message': 'expected JSON body {"exhibit_id":"exhibit_001"}'}

        requested_id = str(parsed.get('exhibit_id') or '').strip()
        exhibit_id = self.resolve_exhibit_id(requested_id) or requested_id
        exhibit = self.exhibits.get(exhibit_id)
        if exhibit is None:
            return HTTPStatus.NOT_FOUND, {'ok': False, 'message': f'unknown exhibit: {requested_id or exhibit_id}'}

        self.ui_select_exhibit_pub.publish(String(data=exhibit_id))
        return HTTPStatus.OK, {
            'ok': True,
            'state': 'MOVING',
            'exhibit_id': exhibit_id,
            'message': f'好的，带您前往{exhibit.name}',
        }

    def handle_start_speaking_request(self, raw_body: bytes) -> tuple[int, Dict[str, Any]]:
        try:
            parsed = json.loads(raw_body.decode('utf-8')) if raw_body else None
        except (UnicodeDecodeError, json.JSONDecodeError):
            parsed = None
        if not isinstance(parsed, dict) or parsed.get('target') != 'current_exhibit':
            return HTTPStatus.BAD_REQUEST, {'ok': False, 'message': 'expected JSON body {"target":"current_exhibit"}'}

        state = self.get_api_state()
        device_state = str(state.get('device_state') or 'IDLE')
        if not state.get('can_start_speaking'):
            return HTTPStatus.CONFLICT, {
                'ok': False,
                'state': device_state,
                'message': '当前状态不能开始讲解，请等待机器人到达展品。',
            }

        self.start_speaking_pub.publish(String(data='current_exhibit'))
        return HTTPStatus.OK, {'ok': True, 'state': 'SPEAKING', 'message': '已请求开始讲解'}

    def handle_end_speaking_request(self, raw_body: bytes) -> tuple[int, Dict[str, Any]]:
        try:
            parsed = json.loads(raw_body.decode('utf-8')) if raw_body else None
        except (UnicodeDecodeError, json.JSONDecodeError):
            parsed = None
        if not isinstance(parsed, dict) or parsed.get('target') != 'current_exhibit':
            return HTTPStatus.BAD_REQUEST, {'ok': False, 'message': 'expected JSON body {"target":"current_exhibit"}'}
        state = self.get_api_state()
        device_state = str(state.get('device_state') or 'IDLE')
        reason = str(parsed.get('reason') or '').strip().lower()
        if device_state not in {'ARRIVED', 'SPEAKING'}:
            return HTTPStatus.CONFLICT, {
                'ok': False,
                'state': device_state,
                'message': '当前状态不需要结束讲解。',
            }
        if device_state == 'ARRIVED' and reason == 'decline':
            self.end_speaking_pub.publish(String(data='decline_current_exhibit'))
            return HTTPStatus.OK, {'ok': True, 'state': 'IDLE', 'message': '已取消讲解，返回待机状态'}
        self.end_speaking_pub.publish(String(data='current_exhibit'))
        return HTTPStatus.OK, {'ok': True, 'state': 'IDLE', 'message': '已请求结束讲解'}

    def get_health_state(self) -> Dict[str, Any]:
        node_names = sorted({name for name, _namespace in self.get_node_names_and_namespaces()})
        node_name_set = set(node_names)
        topic_names = sorted(name for name, _types in self.get_topic_names_and_types())
        topic_name_set = set(topic_names)

        current_exhibit = self.current_exhibit

        return {
            'generated_at': self.now_iso(),
            'current_exhibit': current_exhibit.to_dict() if current_exhibit else {'exhibit_id': None},
            'navigation': {
                'summary': self._navigation_summary,
                'updated_at': self._navigation_summary_at,
            },
            'tts': {
                'busy': self._tts_busy,
                'updated_at': self._tts_busy_at,
            },
            'device_state': {
                **self._device_state,
                'updated_at': self._device_state_at,
            },
            'sign': {
                'last_payload': self._last_sign_payload,
                'updated_at': self._last_sign_at,
            },
            'key_nodes': [
                {
                    'name': node_name,
                    'online': node_name in node_name_set,
                }
                for node_name in self.health_expected_nodes
            ],
            'key_topics': [
                {
                    'name': topic_name,
                    'online': topic_name in topic_name_set,
                }
                for topic_name in [
                    '/sign',
                    self.navigation_status_topic,
                    self.tts_busy_topic,
                    self.device_state_topic,
                    self.start_speaking_topic,
                    self.end_speaking_topic,
                    '/cmd_vel',
                    '/amcl_pose',
                ]
            ],
            'node_count': len(node_names),
            'topic_count': len(topic_names),
            'nodes': node_names,
        }

    def run_http(self) -> None:
        package_share = Path(get_package_share_directory('museum_ui'))
        MuseumUIHandler.pages_dir = str(package_share / 'pages')
        MuseumUIHandler.node_ref = self

        server = HTTPServer(('0.0.0.0', self.http_port), MuseumUIHandler)
        self.get_logger().info(f'HTTP server on :{self.http_port}, root={MuseumUIHandler.pages_dir}')
        server.serve_forever()


def main(args=None):
    rclpy.init(args=args)
    node = MuseumUINode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
