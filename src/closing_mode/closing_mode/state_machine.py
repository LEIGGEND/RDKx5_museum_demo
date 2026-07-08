"""Pure state machine for the closing mode routine.

The state machine has no ROS dependency so it can be unit tested with
mocked signals. The ROS node wires timers and detection callbacks into
`process_detection`, `tick_route` and `cancel`.
"""
import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, List, Optional, Tuple


class State(str, Enum):
    IDLE = 'IDLE'
    STARTING = 'STARTING'
    APPROACH_FORWARD = 'APPROACH_FORWARD'
    SCAN_360 = 'SCAN_360'
    SCAN_WARNING = 'SCAN_WARNING'
    WARNING_COOLDOWN = 'WARNING_COOLDOWN'
    FINAL_FORWARD = 'FINAL_FORWARD'
    COOLDOWN = 'COOLDOWN'
    STOPPED = 'STOPPED'


@dataclass
class RouteStep:
    name: str
    kind: str  # 'forward' or 'turn'
    target: float
    speed: float

    def remaining(self, progress: float) -> float:
        return max(0.0, self.target - progress)


@dataclass
class Route:
    steps: List[RouteStep]
    index: int = 0
    progress: float = 0.0

    def current(self) -> RouteStep:
        return self.steps[self.index]

    def advance(self) -> None:
        if self.index + 1 < len(self.steps):
            self.index += 1
            self.progress = 0.0
        else:
            self.index = len(self.steps)
            self.progress = 0.0

    def is_finished(self) -> bool:
        return self.index >= len(self.steps)


def default_route(
    forward_distance_m: float,
    scan_degrees: float,
    final_forward_distance_m: float,
    linear_speed: float,
    angular_speed: float,
) -> Route:
    return Route(
        steps=[
            RouteStep(name='approach_forward', kind='forward', target=forward_distance_m, speed=linear_speed),
            RouteStep(name='scan_360', kind='turn', target=math.radians(scan_degrees), speed=angular_speed),
            RouteStep(name='final_forward', kind='forward', target=final_forward_distance_m, speed=linear_speed),
        ]
    )


@dataclass
class ClosingModeCallbacks:
    on_state: Callable[[State], None] = field(default=lambda _state: None)
    on_progress: Callable[[float], None] = field(default=lambda _value: None)
    on_drive: Callable[[str, float, float], None] = field(
        default=lambda _kind, _speed, _target: None
    )
    on_light_police: Callable[[bool], None] = field(default=lambda _on: None)
    on_buzzer: Callable[[float], None] = field(default=lambda _duration: None)
    on_announce: Callable[[], None] = field(default=lambda: None)


@dataclass
class ClosingModeConfig:
    forward_distance_m: float = 0.5
    scan_degrees: float = 360.0
    final_forward_distance_m: float = 0.5
    linear_speed: float = 0.10
    angular_speed: float = 0.5
    person_hold_sec: float = 0.6
    warning_buzzer_sec: float = 3.0
    warning_retrigger_suppress_sec: float = 1.0
    cooldown_sec: float = 5.0
    announce_at_warning: bool = True
    detector_armed_in: Tuple[State, ...] = (
        State.SCAN_360,
    )


class ClosingModeStateMachine:
    def __init__(self, config: ClosingModeConfig, callbacks: ClosingModeCallbacks):
        self.config = config
        self.callbacks = callbacks
        self.state: State = State.IDLE
        self.route: Route = default_route(
            config.forward_distance_m,
            config.scan_degrees,
            config.final_forward_distance_m,
            config.linear_speed,
            config.angular_speed,
        )
        self.person_first_seen: Optional[float] = None
        self.person_last_seen: Optional[float] = None
        self.cooldown_until: float = 0.0
        self.warning_cooldown_until: float = 0.0
        self.announce_done = False
        self.buzzer_done = False

    # ---------- public API ----------
    def start(self, now: Optional[float] = None) -> None:
        now = now if now is not None else time.monotonic()
        if self.state not in (State.IDLE, State.STOPPED):
            return
        self.route = default_route(
            self.config.forward_distance_m,
            self.config.scan_degrees,
            self.config.final_forward_distance_m,
            self.config.linear_speed,
            self.config.angular_speed,
        )
        self.person_first_seen = None
        self.person_last_seen = None
        self.cooldown_until = 0.0
        self.warning_cooldown_until = 0.0
        self.announce_done = False
        self.buzzer_done = False
        self._transition(State.STARTING, now=now)

    def cancel(self, now: Optional[float] = None) -> None:
        now = now if now is not None else time.monotonic()
        self._stop_motion()
        self._set_police(False)
        self._transition(State.STOPPED, now=now)

    def process_detection(self, detected: bool, now: Optional[float] = None) -> None:
        now = now if now is not None else time.monotonic()
        if detected and self.state in self.config.detector_armed_in:
            self.person_last_seen = now
            if self.person_first_seen is None:
                self.person_first_seen = now
            elif now - self.person_first_seen >= self.config.person_hold_sec:
                self._enter_scan_warning(now=now)
            return
        if not detected and self.state in self.config.detector_armed_in:
            self.person_first_seen = None
            self.person_last_seen = None

    def tick_route(self, dt_sec: float, now: Optional[float] = None) -> None:
        now = now if now is not None else time.monotonic()
        if self.state == State.STARTING:
            self._set_police(True)
            self._enter_segment(now=now)
            return
        if self.state == State.SCAN_WARNING:
            return
        if self.state == State.WARNING_COOLDOWN:
            if now >= self.warning_cooldown_until:
                self.person_first_seen = None
                self.person_last_seen = None
                self._enter_segment(now=now)
            return
        if self.state in (State.APPROACH_FORWARD, State.SCAN_360, State.FINAL_FORWARD):
            current = self.route.current()
            if current.kind == 'forward':
                self.route.progress += dt_sec * current.speed
            else:
                self.route.progress += dt_sec * abs(current.speed)
            if self.route.progress + 1e-6 >= current.target:
                self.route.progress = current.target
                self._stop_motion()
                self._emit_progress(1.0)
                self.route.advance()
                if self.route.is_finished():
                    self._enter_cooldown(now=now)
                else:
                    self._enter_segment(now=now)
            else:
                if current.kind == 'forward':
                    self._drive_forward(current.speed)
                else:
                    self._drive_turn(current.speed)
                self._emit_progress(self.route.progress / max(current.target, 1e-6))
            return
        if self.state == State.COOLDOWN:
            if now >= self.cooldown_until:
                self._transition(State.IDLE, now=now)
            return
        if self.state in (State.STOPPED, State.IDLE):
            return

    # ---------- private ----------
    def _transition(self, new_state: State, now: float) -> None:
        self.state = new_state
        self.callbacks.on_state(new_state)
        if new_state == State.COOLDOWN:
            self.cooldown_until = now + self.config.cooldown_sec
        if new_state == State.IDLE:
            self._set_police(False)
            self._stop_motion()

    def _enter_segment(self, now: float) -> None:
        if self.route.is_finished():
            self._enter_cooldown(now=now)
            return
        step = self.route.current()
        if step.kind == 'forward':
            if step.name == 'approach_forward':
                self._transition(State.APPROACH_FORWARD, now=now)
            else:
                self._transition(State.FINAL_FORWARD, now=now)
        elif step.kind == 'turn':
            self._transition(State.SCAN_360, now=now)
        self._drive_for_step(step)

    def _drive_for_step(self, step: RouteStep) -> None:
        if step.kind == 'forward':
            self._drive_forward(step.speed)
        else:
            self._drive_turn(step.speed)

    def _drive_forward(self, speed: float) -> None:
        self.callbacks.on_drive('forward', speed, 0.0)

    def _drive_turn(self, speed: float) -> None:
        self.callbacks.on_drive('turn', abs(speed), 0.0)

    def _stop_motion(self) -> None:
        self.callbacks.on_drive('stop', 0.0, 0.0)

    def _set_police(self, on: bool) -> None:
        self.callbacks.on_light_police(on)

    def _enter_scan_warning(self, now: float) -> None:
        self._stop_motion()
        self._transition(State.SCAN_WARNING, now=now)
        if not self.buzzer_done:
            self.callbacks.on_buzzer(self.config.warning_buzzer_sec)
            self.buzzer_done = True
        if self.config.announce_at_warning and not self.announce_done:
            self.callbacks.on_announce()
            self.announce_done = True
        self.person_first_seen = None
        self.person_last_seen = None
        if not self.route.is_finished():
            self.route.progress = self.route.current().target
            self.route.advance()
        self.warning_cooldown_until = (
            now + self.config.warning_buzzer_sec + self.config.warning_retrigger_suppress_sec
        )
        self._transition(State.WARNING_COOLDOWN, now=now)

    def _enter_cooldown(self, now: float) -> None:
        self._stop_motion()
        self._transition(State.COOLDOWN, now=now)

    def _emit_progress(self, value: float) -> None:
        overall = (
            sum(step.target for step in self.route.steps)
            if self.route.steps else 1.0
        )
        completed = sum(self.route.steps[i].target for i in range(self.route.index)) + self.route.progress
        self.callbacks.on_progress(min(1.0, completed / max(overall, 1e-6)))
