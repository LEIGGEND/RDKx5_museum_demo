import argparse
import contextlib
import math
import sys
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Float32, String

from ai_msgs.msg import PerceptionTargets

from closing_mode.chassis_serial import ChassisSerial, DriveState
from closing_mode.state_machine import (
    ClosingModeCallbacks,
    ClosingModeConfig,
    ClosingModeStateMachine,
    State,
)


class ClosingModeNode(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__('closing_mode_node')

        self.declare_parameter('serial_port', args.serial_port)
        self.declare_parameter('serial_baudrate', args.serial_baudrate)
        self.declare_parameter('detection_topic', args.detection_topic)
        self.declare_parameter('state_topic', args.state_topic)
        self.declare_parameter('progress_topic', args.progress_topic)
        self.declare_parameter('tts_topic', args.tts_topic)
        self.declare_parameter('police_mode_id', 4)
        self.declare_parameter('light_color_r', 255)
        self.declare_parameter('light_color_g', 0)
        self.declare_parameter('light_color_b', 0)
        self.declare_parameter('light_speed', 5)
        self.declare_parameter('light_period', 5)
        self.declare_parameter('route_forward_distance_m', 0.5)
        self.declare_parameter('route_turn_degrees', 360.0)
        self.declare_parameter('route_final_forward_distance_m', 0.5)
        self.declare_parameter('route_linear_speed_m_s', 0.10)
        self.declare_parameter('route_angular_speed_rad_s', 0.5)
        self.declare_parameter('person_hold_sec', 0.6)
        self.declare_parameter('warning_buzzer_sec', 3.0)
        self.declare_parameter('warning_retrigger_suppress_sec', 1.0)
        self.declare_parameter('cooldown_sec', 5.0)
        self.declare_parameter('announcement_text', '时间到了请离开场馆')
        self.declare_parameter('enable_drive', True)

        self.chassis = ChassisSerial(
            ports=(self.get_parameter('serial_port').value,),
            baudrate=int(self.get_parameter('serial_baudrate').value),
        )
        self.config = ClosingModeConfig(
            forward_distance_m=float(self.get_parameter('route_forward_distance_m').value),
            scan_degrees=float(self.get_parameter('route_turn_degrees').value),
            final_forward_distance_m=float(self.get_parameter('route_final_forward_distance_m').value),
            linear_speed=float(self.get_parameter('route_linear_speed_m_s').value),
            angular_speed=float(self.get_parameter('route_angular_speed_rad_s').value),
            person_hold_sec=float(self.get_parameter('person_hold_sec').value),
            warning_buzzer_sec=float(self.get_parameter('warning_buzzer_sec').value),
            warning_retrigger_suppress_sec=float(
                self.get_parameter('warning_retrigger_suppress_sec').value
            ),
            cooldown_sec=float(self.get_parameter('cooldown_sec').value),
        )

        self.state_pub = self.create_publisher(
            String, self.get_parameter('state_topic').value, 10
        )
        self.progress_pub = self.create_publisher(
            Float32, self.get_parameter('progress_topic').value, 10
        )
        self.tts_pub = self.create_publisher(
            String, self.get_parameter('tts_topic').value, 10
        )
        self.announcement_text = str(self.get_parameter('announcement_text').value)
        self.enable_drive = bool(self.get_parameter('enable_drive').value)
        self.police_mode = int(self.get_parameter('police_mode_id').value)
        self.light_speed = int(self.get_parameter('light_speed').value)
        self.light_period = int(self.get_parameter('light_period').value)
        self.light_rgb = (
            int(self.get_parameter('light_color_r').value),
            int(self.get_parameter('light_color_g').value),
            int(self.get_parameter('light_color_b').value),
        )

        self.state_machine = ClosingModeStateMachine(
            config=self.config,
            callbacks=ClosingModeCallbacks(
                on_state=self._on_state,
                on_progress=self._on_progress,
                on_drive=self._on_drive,
                on_light_police=self._on_police,
                on_buzzer=self._on_buzzer,
                on_announce=self._on_announce,
            ),
        )

        self._last_tick = time.monotonic()
        self._last_state: Optional[State] = None
        self._create_start_stop_services()
        self.create_subscription(
            PerceptionTargets,
            self.get_parameter('detection_topic').value,
            self._detection_callback,
            10,
        )
        self._timer = self.create_timer(0.1, self._tick)

    def _create_start_stop_services(self) -> None:
        self._start_service = self.create_service(
            std_srvs.Trigger, '~/start', self._handle_start
        ) if _has_trigger() else None
        self._stop_service = self.create_service(
            std_srvs.Trigger, '~/stop', self._handle_stop
        ) if _has_trigger() else None

    def _handle_start(self, request, response):
        if self.enable_drive:
            self.state_machine.start()
            response.success = True
            response.message = 'closing mode started'
        else:
            response.success = False
            response.message = 'drive permission not granted; set enable_drive true'
        return response

    def _handle_stop(self, request, response):
        self.state_machine.cancel()
        response.success = True
        response.message = 'closing mode stopped'
        return response

    def _detection_callback(self, msg: PerceptionTargets) -> None:
        detected = any(
            target.rois and any(roi.type.lower() in ('body', 'person', '人体') for roi in target.rois)
            for target in msg.targets
        )
        self.state_machine.process_detection(detected)

    def _tick(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(0.5, now - self._last_tick))
        self._last_tick = now
        self.state_machine.tick_route(dt, now=now)
        if self.state_machine.state is State.COOLDOWN:
            remaining = self.state_machine.cooldown_until - now
            self._on_progress(1.0 - max(0.0, remaining / max(self.config.cooldown_sec, 1e-6)))
        if self.state_machine.state is not self._last_state:
            self._last_state = self.state_machine.state
            msg = String()
            msg.data = self.state_machine.state.value
            self.state_pub.publish(msg)

    def _on_state(self, state: State) -> None:
        self.get_logger().info(f'closing mode state: {state.value}')
        msg = String()
        msg.data = state.value
        self.state_pub.publish(msg)
        self._last_state = state

    def _on_progress(self, value: float) -> None:
        msg = Float32()
        msg.data = float(value)
        self.progress_pub.publish(msg)

    def _on_drive(self, kind: str, speed: float, _target: float) -> None:
        if not self.enable_drive and kind != 'stop':
            return
        try:
            if kind == 'forward':
                self.chassis.set_speed(DriveState(vx_m_s=speed))
            elif kind == 'turn':
                self.chassis.set_speed(DriveState(wz_rad_s=speed))
            else:
                self.chassis.stop()
        except Exception as exc:
            self.get_logger().warn(f'chassis drive failed: {exc}')

    def _on_police(self, on: bool) -> None:
        try:
            if on:
                self.chassis.set_rgb(self.police_mode, self.light_speed, self.light_period, self.light_rgb)
            else:
                self.chassis.set_rgb(1, self.light_speed, self.light_period, (0, 0, 0))
        except Exception as exc:
            self.get_logger().warn(f'chassis light failed: {exc}')

    def _on_buzzer(self, duration: float) -> None:
        try:
            self.chassis.beep(duration)
        except Exception as exc:
            self.get_logger().warn(f'buzzer failed: {exc}')

    def _on_announce(self) -> None:
        msg = String()
        msg.data = self.announcement_text
        self.tts_pub.publish(msg)
        self.get_logger().info(f'announcement: {msg.data}')

def _has_trigger() -> bool:
    try:
        from std_srvs.srv import Trigger  # noqa: F401
        return True
    except Exception:
        return False


import std_srvs.srv as std_srvs  # noqa: E402


def main(args=None) -> None:
    raw_args = sys.argv[1:] if args is None else args
    parser = argparse.ArgumentParser(description='Museum closing mode routine')
    parser.add_argument('--serial-port', default='/dev/ttyACM0')
    parser.add_argument('--serial-baudrate', type=int, default=230400)
    parser.add_argument('--detection-topic', default='/hobot_mono2d_body_detection')
    parser.add_argument('--state-topic', default='/closing_mode/state')
    parser.add_argument('--progress-topic', default='/closing_mode/route_progress')
    parser.add_argument('--tts-topic', default='/tts_text')
    cli_args = parser.parse_args(remove_ros_args(args=raw_args))
    rclpy.init(args=raw_args)
    node = ClosingModeNode(cli_args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        with contextlib.suppress(BaseException):
            node.state_machine.cancel()
        with contextlib.suppress(BaseException):
            node.chassis.cleanup()
        with contextlib.suppress(BaseException):
            node.destroy_node()
        with contextlib.suppress(BaseException):
            rclpy.shutdown()


if __name__ == '__main__':
    main()
