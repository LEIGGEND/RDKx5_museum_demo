from __future__ import annotations

import math
import threading
import time
from typing import Any

import pytest

import museum_pointing_selector_gui.navigation_client as navigation_client_module
from museum_pointing_selector_gui.navigation_client import (
    NavigationCanceledError,
    NavigationClientError,
    Ros2CliNavigationClient,
)


def test_build_goal_payload_defaults_to_identity_orientation() -> None:
    client = Ros2CliNavigationClient()
    payload = client._build_goal_payload(x=1.25, y=-0.5, yaw=None)
    assert 'frame_id: map' in payload
    assert 'x: 1.250000' in payload
    assert 'y: -0.500000' in payload
    assert 'z: 0.000000, w: 1.000000' in payload


def test_build_goal_payload_converts_yaw_to_quaternion() -> None:
    client = Ros2CliNavigationClient()
    payload = client._build_goal_payload(x=0.0, y=0.0, yaw=math.pi / 2.0)
    assert 'z: 0.707107' in payload
    assert 'w: 0.707107' in payload


def test_parse_send_goal_output_extracts_succeeded_status() -> None:
    client = Ros2CliNavigationClient()
    result = client._parse_send_goal_output(
        'Waiting for an action server to become available...\n'
        'Goal accepted with ID: 123\n'
        'Result:\n'
        '    status: SUCCEEDED'
    )
    assert result.status == 'SUCCEEDED'


def test_parse_send_goal_output_rejects_failed_status() -> None:
    client = Ros2CliNavigationClient()
    with pytest.raises(NavigationClientError):
        client._parse_send_goal_output(
            'Goal accepted with ID: 123\nResult:\n    status: ABORTED'
        )


def test_parse_send_goal_output_rejects_goal_accepted_without_result() -> None:
    client = Ros2CliNavigationClient()
    with pytest.raises(NavigationClientError):
        client._parse_send_goal_output('Goal accepted with ID: 123')


def test_feedback_message_formats_distance_remaining() -> None:
    client = Ros2CliNavigationClient()
    message = client._feedback_message_for_line('distance_remaining: 1.2345')
    assert message == 'Navigation: distance remaining 1.23 m'


def test_feedback_message_reports_recoveries() -> None:
    client = Ros2CliNavigationClient()
    message = client._feedback_message_for_line('number_of_recoveries: 2')
    assert message == 'Navigation: recoveries 2'


def test_navigate_to_pose_streams_feedback(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        navigation_client_module,
        'ACTION_SEND_GOAL_TEMPLATE',
        "python3 -c \"import time; print('Waiting for an action server to become available...', flush=True); print('Goal accepted with ID: 123', flush=True); print('distance_remaining: 1.25', flush=True); time.sleep(0.05); print('Result:', flush=True); print('    status: SUCCEEDED', flush=True)\"",
    )
    client = Ros2CliNavigationClient(request_timeout_sec=2.0)
    feedback_messages: list[str] = []
    result = client.navigate_to_pose(
        x=0.0,
        y=0.0,
        feedback_callback=feedback_messages.append,
    )
    assert result.status == 'SUCCEEDED'
    assert feedback_messages == [
        'Navigation: waiting for Nav2 action server...',
        'Navigation: goal accepted, waiting for progress...',
        'Navigation: distance remaining 1.25 m',
    ]


def test_navigate_to_pose_can_be_canceled(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        navigation_client_module,
        'ACTION_SEND_GOAL_TEMPLATE',
        "python3 -c \"import time; print('Goal accepted with ID: 123', flush=True); print('distance_remaining: 1.25', flush=True); time.sleep(5.0)\"",
    )
    client = Ros2CliNavigationClient(request_timeout_sec=10.0)
    cancel_event = threading.Event()

    def _trigger_cancel() -> None:
        time.sleep(0.2)
        cancel_event.set()

    threading.Thread(target=_trigger_cancel, daemon=True).start()

    with pytest.raises(NavigationCanceledError):
        client.navigate_to_pose(x=0.0, y=0.0, cancel_event=cancel_event)


def test_navigate_to_pose_starts_new_session(monkeypatch: pytest.MonkeyPatch) -> None:
    recorded_kwargs: dict[str, Any] = {}

    class _FakePipe:
        def __init__(self, lines: list[str]) -> None:
            self._lines = list(lines)

        def readline(self) -> str:
            if self._lines:
                return self._lines.pop(0)
            return ''

        def close(self) -> None:
            return None

    class _FakePopen:
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            del args
            recorded_kwargs.update(kwargs)
            self.stdout = _FakePipe([
                'Goal accepted with ID: 123\n',
                'Result:\n',
                '    status: SUCCEEDED\n',
            ])
            self.stderr = _FakePipe([])
            self.returncode = 0
            self.pid = 12345

        def poll(self) -> int:
            return 0

        def wait(self, timeout: float) -> int:
            del timeout
            return 0

    monkeypatch.setattr(navigation_client_module.subprocess, 'Popen', _FakePopen)

    client = Ros2CliNavigationClient(request_timeout_sec=2.0)
    result = client.navigate_to_pose(x=0.0, y=0.0)
    assert result.status == 'SUCCEEDED'
    assert recorded_kwargs['start_new_session'] is True
