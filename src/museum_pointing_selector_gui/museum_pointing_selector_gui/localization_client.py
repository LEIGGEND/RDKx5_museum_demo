from __future__ import annotations

import re
import subprocess
import time
from dataclasses import dataclass
from typing import Optional


WORKDIR = '/root/robot_ws'
SERVICE_CALL_TEMPLATE = (
    'source envs.sh && source install/setup.bash && '
    'ros2 service call {service_name} std_srvs/srv/Trigger'
)

_TRIGGER_SUCCESS_RE = re.compile(r'success=(True|False)')
_TRIGGER_MESSAGE_RE = re.compile(r"message='([^']*)'")
_STATE_RE = re.compile(r'state=([A-Z_]+)')
_FLOAT_FIELD_RE = re.compile(r'([xy]|yaw)=(-?\d+(?:\.\d+)?)')


class LocalizationClientError(RuntimeError):
    pass


@dataclass(frozen=True)
class LocalizationSnapshot:
    state: str
    message: str
    x: Optional[float] = None
    y: Optional[float] = None
    yaw: Optional[float] = None


@dataclass(frozen=True)
class LocalizationPose:
    x: float
    y: float
    yaw: float


class Ros2CliLocalizationClient:
    def __init__(
        self,
        *,
        localize_service: str = '/amcl_global_localizer/localize',
        state_service: str = '/amcl_global_localizer/state',
        request_timeout_sec: float = 10.0,
        poll_interval_sec: float = 1.0,
    ) -> None:
        self.localize_service = localize_service
        self.state_service = state_service
        self.request_timeout_sec = max(1.0, float(request_timeout_sec))
        self.poll_interval_sec = max(0.1, float(poll_interval_sec))

    def trigger_localization(self) -> str:
        snapshot = self._call_trigger_service(self.localize_service)
        if snapshot.state:
            return snapshot.message
        if not snapshot.message:
            return 'global localization requested'
        return snapshot.message

    def wait_for_pose(self, timeout_sec: float) -> LocalizationPose:
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        last_snapshot: Optional[LocalizationSnapshot] = None
        while time.monotonic() < deadline:
            snapshot = self._call_trigger_service(self.state_service)
            last_snapshot = snapshot
            if snapshot.state == 'SUCCEEDED':
                if snapshot.x is None or snapshot.y is None or snapshot.yaw is None:
                    raise LocalizationClientError(
                        'localization succeeded but pose fields were missing'
                    )
                return LocalizationPose(snapshot.x, snapshot.y, snapshot.yaw)
            if snapshot.state == 'FAILED':
                raise LocalizationClientError(snapshot.message or 'localization failed')
            time.sleep(self.poll_interval_sec)
        if last_snapshot is None:
            raise LocalizationClientError('localization state never became available')
        raise LocalizationClientError(
            f'localization timed out while state={last_snapshot.state or "UNKNOWN"}'
        )

    def localize_and_wait(self, timeout_sec: float) -> LocalizationPose:
        self.trigger_localization()
        return self.wait_for_pose(timeout_sec)

    def _call_trigger_service(self, service_name: str) -> LocalizationSnapshot:
        command = SERVICE_CALL_TEMPLATE.format(service_name=service_name)
        try:
            completed = subprocess.run(
                ['bash', '-lc', command],
                cwd=WORKDIR,
                capture_output=True,
                text=True,
                timeout=self.request_timeout_sec,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise LocalizationClientError(
                f'ros2 service call timed out for {service_name} after '
                f'{self.request_timeout_sec:.1f}s'
            ) from exc
        output = '\n'.join(
            part for part in (completed.stdout.strip(), completed.stderr.strip()) if part
        )
        if completed.returncode != 0:
            raise LocalizationClientError(
                output or f'ros2 service call failed for {service_name}'
            )
        return self._parse_trigger_output(output)

    def _parse_trigger_output(self, output: str) -> LocalizationSnapshot:
        success_match = _TRIGGER_SUCCESS_RE.search(output)
        message_match = _TRIGGER_MESSAGE_RE.search(output)
        state_match = _STATE_RE.search(output)
        state = state_match.group(1) if state_match else ''
        message = message_match.group(1) if message_match else output.strip()

        if success_match is None:
            raise LocalizationClientError(f'unexpected trigger response: {output}')
        if success_match.group(1) == 'False' and service_name_is_not_state(message, state):
            raise LocalizationClientError(message or 'trigger service reported failure')

        x = None
        y = None
        yaw = None
        for key, value in _FLOAT_FIELD_RE.findall(message):
            numeric = float(value)
            if key == 'x':
                x = numeric
            elif key == 'y':
                y = numeric
            elif key == 'yaw':
                yaw = numeric
        return LocalizationSnapshot(state=state, message=message, x=x, y=y, yaw=yaw)


def service_name_is_not_state(message: str, state: str) -> bool:
    del message
    return not state


__all__ = [
    'LocalizationClientError',
    'LocalizationPose',
    'LocalizationSnapshot',
    'Ros2CliLocalizationClient',
]
