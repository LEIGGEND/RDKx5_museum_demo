from __future__ import annotations

import math
import os
import queue
import re
import shlex
import signal
import subprocess
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, TextIO


WORKDIR = '/root/robot_ws'
ACTION_SEND_GOAL_TEMPLATE = (
    'source envs.sh && source install/setup.bash && '
    'ros2 action send_goal --feedback {action_name} {action_type} {goal_payload}'
)

_SUCCESS_STATUS_RE = re.compile(r'(?:status:\s*|STATUS_)(SUCCEEDED)', re.IGNORECASE)
_FAILURE_STATUS_RE = re.compile(
    r'(?:status:\s*|STATUS_)(ABORTED|CANCELED|CANCELLED|FAILED|REJECTED)',
    re.IGNORECASE,
)
_WAITING_FOR_SERVER_RE = re.compile(r'waiting for an action server', re.IGNORECASE)
_GOAL_ACCEPTED_RE = re.compile(r'goal accepted with id', re.IGNORECASE)
_DISTANCE_REMAINING_RE = re.compile(r'distance_remaining:\s*(-?\d+(?:\.\d+)?)', re.IGNORECASE)
_RECOVERIES_RE = re.compile(r'number_of_recoveries:\s*(\d+)', re.IGNORECASE)


class NavigationClientError(RuntimeError):
    pass


class NavigationCanceledError(NavigationClientError):
    pass


@dataclass(frozen=True)
class NavigationResult:
    status: str
    message: str


class Ros2CliNavigationClient:
    def __init__(
        self,
        *,
        action_name: str = '/navigate_to_pose',
        action_type: str = 'nav2_msgs/action/NavigateToPose',
        request_timeout_sec: float = 300.0,
    ) -> None:
        self.action_name = action_name
        self.action_type = action_type
        self.request_timeout_sec = max(1.0, float(request_timeout_sec))

    def navigate_to_pose(
        self,
        *,
        x: float,
        y: float,
        yaw: Optional[float] = None,
        feedback_callback: Optional[Callable[[str], None]] = None,
        cancel_event: Optional[threading.Event] = None,
    ) -> NavigationResult:
        goal_payload = shlex.quote(self._build_goal_payload(x=x, y=y, yaw=yaw))
        command = ACTION_SEND_GOAL_TEMPLATE.format(
            action_name=self.action_name,
            action_type=self.action_type,
            goal_payload=goal_payload,
        )
        process = subprocess.Popen(
            ['bash', '-lc', command],
            cwd=WORKDIR,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        if process.stdout is None or process.stderr is None:
            self._terminate_process(process)
            raise NavigationClientError('ros2 action send_goal did not expose stdout/stderr')

        effective_cancel_event = cancel_event or threading.Event()
        stdout_lines: list[str] = []
        stderr_lines: list[str] = []
        stream_events: queue.Queue[tuple[str, Optional[str]]] = queue.Queue()
        stream_threads = [
            threading.Thread(
                target=_pump_stream_lines,
                args=(process.stdout, 'stdout', stream_events),
                daemon=True,
            ),
            threading.Thread(
                target=_pump_stream_lines,
                args=(process.stderr, 'stderr', stream_events),
                daemon=True,
            ),
        ]
        for thread in stream_threads:
            thread.start()

        closed_streams: set[str] = set()
        last_feedback_message: Optional[str] = None
        deadline = time.monotonic() + self.request_timeout_sec
        try:
            while len(closed_streams) < 2 or process.poll() is None:
                if effective_cancel_event.is_set():
                    self._terminate_process(process)
                    raise NavigationCanceledError('navigation canceled by operator')

                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    self._terminate_process(process)
                    raise NavigationClientError(
                        f'ros2 action send_goal timed out for {self.action_name} after '
                        f'{self.request_timeout_sec:.1f}s'
                    )

                try:
                    stream_name, line = stream_events.get(timeout=min(0.2, remaining))
                except queue.Empty:
                    if process.poll() is not None and len(closed_streams) >= 2:
                        break
                    continue

                if line is None:
                    closed_streams.add(stream_name)
                    continue

                stripped_line = line.strip()
                if not stripped_line:
                    continue

                if stream_name == 'stdout':
                    stdout_lines.append(stripped_line)
                    feedback_message = self._feedback_message_for_line(stripped_line)
                    if (
                        feedback_message is not None
                        and feedback_callback is not None
                        and feedback_message != last_feedback_message
                    ):
                        feedback_callback(feedback_message)
                        last_feedback_message = feedback_message
                else:
                    stderr_lines.append(stripped_line)
        finally:
            if process.poll() is None:
                self._terminate_process(process)
            for thread in stream_threads:
                thread.join(timeout=0.5)

        stdout_text = '\n'.join(stdout_lines).strip()
        stderr_text = '\n'.join(stderr_lines).strip()
        output = '\n'.join(part for part in (stdout_text, stderr_text) if part)
        if process.returncode != 0:
            if effective_cancel_event.is_set():
                raise NavigationCanceledError('navigation canceled by operator')
            raise NavigationClientError(
                output or f'ros2 action send_goal failed for {self.action_name}'
            )
        return self._parse_send_goal_output(stdout_text)

    def _build_goal_payload(self, *, x: float, y: float, yaw: Optional[float]) -> str:
        orientation_z, orientation_w = _yaw_to_quaternion(yaw)
        return (
            '{pose: {header: {frame_id: map}, pose: {'
            f'position: {{x: {float(x):.6f}, y: {float(y):.6f}, z: 0.0}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {orientation_z:.6f}, w: {orientation_w:.6f}}}'
            '}}}'
        )

    def _parse_send_goal_output(self, output: str) -> NavigationResult:
        normalized_output = output.strip()
        failure_match = _FAILURE_STATUS_RE.search(output)
        if failure_match is not None:
            status = failure_match.group(1).upper().replace('CANCELLED', 'CANCELED')
            raise NavigationClientError(
                f'navigation goal finished with status {status}: {normalized_output}'
            )

        success_match = _SUCCESS_STATUS_RE.search(output)
        if success_match is not None:
            return NavigationResult(status='SUCCEEDED', message=normalized_output)

        raise NavigationClientError(f'unexpected navigation action response: {output}')

    def _feedback_message_for_line(self, line: str) -> Optional[str]:
        if _WAITING_FOR_SERVER_RE.search(line):
            return 'Navigation: waiting for Nav2 action server...'
        if _GOAL_ACCEPTED_RE.search(line):
            return 'Navigation: goal accepted, waiting for progress...'

        distance_match = _DISTANCE_REMAINING_RE.search(line)
        if distance_match is not None:
            return f'Navigation: distance remaining {float(distance_match.group(1)):.2f} m'

        recoveries_match = _RECOVERIES_RE.search(line)
        if recoveries_match is not None:
            return f'Navigation: recoveries {int(recoveries_match.group(1))}'
        return None

    def _terminate_process(self, process: subprocess.Popen[str]) -> None:
        if process.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(process.pid), signal.SIGKILL)
            except ProcessLookupError:
                return
            process.wait(timeout=2.0)


def _pump_stream_lines(
    pipe: TextIO,
    stream_name: str,
    sink: queue.Queue[tuple[str, Optional[str]]],
) -> None:
    try:
        for line in iter(pipe.readline, ''):
            sink.put((stream_name, line))
    finally:
        try:
            pipe.close()
        finally:
            sink.put((stream_name, None))


def _yaw_to_quaternion(yaw: Optional[float]) -> tuple[float, float]:
    if yaw is None:
        return 0.0, 1.0
    half_yaw = float(yaw) / 2.0
    return math.sin(half_yaw), math.cos(half_yaw)


__all__ = [
    'NavigationClientError',
    'NavigationCanceledError',
    'NavigationResult',
    'Ros2CliNavigationClient',
]
