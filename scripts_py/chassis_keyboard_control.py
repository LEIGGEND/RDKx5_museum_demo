#!/usr/bin/env python3
import argparse
import contextlib
import select
import sys
import termios
import time
import tty
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence

try:
    import serial
except ImportError:  # pragma: no cover - exercised on target systems without pyserial
    serial = None


HEADER = (0xAA, 0x55)
BAUDRATE = 230400
DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyTHS1", "/dev/ttyUSB0")

ID_SPEED = 0x50
ID_IMU_CALIBRATE = 0x51
ID_RGB_EFFECT = 0x52
ID_RGB_SAVE = 0x53
ID_BUZZER = 0x54
ID_MODEL_CHECK = 0x5A

MODE_NAMES = {
    1: "solid",
    2: "breath",
    3: "colorful",
    4: "police",
    5: "eyes",
    6: "marquee",
}

COLORS = (
    ("white", (255, 255, 255)),
    ("red", (255, 0, 0)),
    ("green", (0, 255, 0)),
    ("blue", (0, 0, 255)),
    ("cyan", (0, 255, 255)),
    ("magenta", (255, 0, 255)),
    ("yellow", (255, 255, 0)),
    ("warm", (255, 180, 80)),
    ("dim white", (64, 64, 64)),
)


@dataclass
class DriveState:
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    wz_rad_s: float = 0.0


class XProtocolSerial:
    def __init__(self, port: str, baudrate: int, verbose: bool = False):
        if serial is None:
            raise RuntimeError("pyserial is not installed; run: python3 -m pip install pyserial")
        self.port = port
        self.baudrate = baudrate
        self.verbose = verbose
        self.serial = serial.Serial(port=port, baudrate=baudrate, timeout=0.1)

    def close(self) -> None:
        self.serial.close()

    def send_frame(self, frame_id: int, data: Sequence[int] = ()) -> bytes:
        payload = [int(value) & 0xFF for value in data]
        frame_len = len(payload) + 5
        frame = bytearray([HEADER[0], HEADER[1], frame_len, frame_id & 0xFF])
        frame.extend(payload)
        frame.append(sum(frame) & 0xFF)
        self.serial.write(frame)
        self.serial.flush()
        if self.verbose:
            print("tx", frame.hex(" "))
        return bytes(frame)

    def set_rgb(self, mode: int, speed: int, period: int, rgb: Sequence[int]) -> None:
        r, g, b = (clamp_byte(value) for value in rgb)
        self.send_frame(ID_RGB_EFFECT, [mode, speed, period, r, g, b])

    def save_rgb(self) -> None:
        self.send_frame(ID_RGB_SAVE)

    def set_buzzer(self, enabled: bool) -> None:
        self.send_frame(ID_BUZZER, [1 if enabled else 0])

    def calibrate_imu(self) -> None:
        self.send_frame(ID_IMU_CALIBRATE)

    def check_model(self) -> None:
        self.send_frame(ID_MODEL_CHECK)

    def set_speed(self, drive: DriveState) -> None:
        data = []
        data.extend(int16_be(round(drive.vx_m_s * 1000.0)))
        data.extend(int16_be(round(drive.vy_m_s * 1000.0)))
        data.extend(int16_be(round(drive.wz_rad_s * 1000.0)))
        self.send_frame(ID_SPEED, data)

    def stop(self) -> None:
        self.set_speed(DriveState())


def clamp_byte(value: int) -> int:
    return max(0, min(255, int(value)))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def int16_be(value: int) -> list[int]:
    value = max(-32768, min(32767, int(value)))
    if value < 0:
        value = (1 << 16) + value
    return [(value >> 8) & 0xFF, value & 0xFF]


def scale_rgb(rgb: Sequence[int], brightness: int) -> tuple[int, int, int]:
    brightness = clamp_byte(brightness)
    return tuple(clamp_byte(channel * brightness // 255) for channel in rgb)


def open_serial(preferred_port: Optional[str], baudrate: int, verbose: bool) -> XProtocolSerial:
    ports = (preferred_port,) if preferred_port else DEFAULT_PORTS
    errors = []
    for port in ports:
        try:
            return XProtocolSerial(port, baudrate, verbose=verbose)
        except Exception as exc:
            errors.append(f"{port}: {exc}")
    print("Failed to open serial port.", file=sys.stderr)
    print("Checked ports:", file=sys.stderr)
    for error in errors:
        print(f"  {error}", file=sys.stderr)
    print("Please check /dev/ttyACM0, /dev/ttyTHS1, /dev/ttyUSB0 and permissions.", file=sys.stderr)
    raise SystemExit(2)


@contextlib.contextmanager
def raw_terminal():
    if not sys.stdin.isatty():
        raise RuntimeError("interactive keyboard control requires a TTY")
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        yield
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


def read_key(timeout: float = 0.1) -> Optional[str]:
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
    if not readable:
        return None
    return sys.stdin.read(1)


def print_help(enable_drive: bool) -> None:
    drive_text = "enabled" if enable_drive else "disabled"
    print(
        """
OpenCTR/Tarkbot X-Protocol keyboard control

Lights:
  1..6  set mode: 1 solid, 2 breath, 3 colorful, 4 police, 5 eyes, 6 marquee
  c/C   next/previous color preset
  ]/[   brightness up/down
  z     turn light off
  f     save current light effect to EEPROM
  0     demo: next mode + next color

Buzzer:
  m     buzzer on/off
  n     short beep
  N     double beep
  M     long beep

Other chassis commands:
  i     IMU calibration
  t     model check
  h     show this help
  q     quit
""".strip()
    )
    print(f"\nDrive keys are {drive_text}.")
    if enable_drive:
        print("  w/s   forward/backward speed +/-0.1 m/s")
        print("  a/d   angular speed +/-0.3 rad/s")
        print("  x     stop motion")
    else:
        print("  w/s/a/d/x print a warning only; use --enable-drive to send speed frames")
    print()


def describe_light(mode: int, color_name: str, brightness: int, rgb: Sequence[int]) -> str:
    return (
        f"mode={mode}({MODE_NAMES.get(mode, 'unknown')}) "
        f"color={color_name} brightness={brightness} rgb={tuple(rgb)}"
    )


def send_light(proto: XProtocolSerial, mode: int, speed: int, period: int, color_index: int, brightness: int) -> None:
    color_name, preset_rgb = COLORS[color_index]
    rgb = scale_rgb(preset_rgb, brightness)
    proto.set_rgb(mode, speed, period, rgb)
    print(describe_light(mode, color_name, brightness, rgb))


def beep(proto: XProtocolSerial, duration: float) -> None:
    proto.set_buzzer(True)
    time.sleep(duration)
    proto.set_buzzer(False)


def run(args: argparse.Namespace) -> int:
    proto = open_serial(args.port, args.baudrate, args.verbose)
    mode = 1
    effect_speed = args.effect_speed
    effect_period = args.effect_period
    color_index = 0
    brightness = args.brightness
    buzzer_enabled = False
    drive = DriveState()

    print(f"Opened serial port {proto.port} at {proto.baudrate} baud")
    print_help(args.enable_drive)

    try:
        with raw_terminal():
            while True:
                key = read_key()
                if key is None:
                    continue

                if key == "q":
                    print("quit")
                    return 0
                if key == "h":
                    print_help(args.enable_drive)
                    continue
                if key in "123456":
                    mode = int(key)
                    send_light(proto, mode, effect_speed, effect_period, color_index, brightness)
                    continue
                if key == "c":
                    color_index = (color_index + 1) % len(COLORS)
                    send_light(proto, mode, effect_speed, effect_period, color_index, brightness)
                    continue
                if key == "C":
                    color_index = (color_index - 1) % len(COLORS)
                    send_light(proto, mode, effect_speed, effect_period, color_index, brightness)
                    continue
                if key == "]":
                    brightness = clamp_byte(brightness + args.brightness_step)
                    send_light(proto, mode, effect_speed, effect_period, color_index, brightness)
                    continue
                if key == "[":
                    brightness = clamp_byte(brightness - args.brightness_step)
                    send_light(proto, mode, effect_speed, effect_period, color_index, brightness)
                    continue
                if key == "z":
                    proto.set_rgb(1, effect_speed, effect_period, (0, 0, 0))
                    print("light off")
                    continue
                if key == "f":
                    proto.save_rgb()
                    print("saved current light effect")
                    continue
                if key == "m":
                    buzzer_enabled = not buzzer_enabled
                    proto.set_buzzer(buzzer_enabled)
                    print("buzzer", "on" if buzzer_enabled else "off")
                    continue
                if key == "n":
                    beep(proto, 0.12)
                    buzzer_enabled = False
                    print("short beep")
                    continue
                if key == "N":
                    beep(proto, 0.12)
                    time.sleep(0.12)
                    beep(proto, 0.12)
                    buzzer_enabled = False
                    print("double beep")
                    continue
                if key == "M":
                    beep(proto, 0.8)
                    buzzer_enabled = False
                    print("long beep")
                    continue
                if key == "0":
                    mode = mode + 1 if mode < 6 else 1
                    color_index = (color_index + 1) % len(COLORS)
                    send_light(proto, mode, effect_speed, effect_period, color_index, brightness)
                    continue
                if key == "i":
                    proto.calibrate_imu()
                    print("sent IMU calibration")
                    continue
                if key == "t":
                    proto.check_model()
                    print("sent model check")
                    continue
                if key in "wsadx":
                    handle_drive_key(proto, drive, key, args.enable_drive)
                    continue

                if key not in ("\n", "\r", " "):
                    print(f"unknown key {key!r}; press h for help")
    except KeyboardInterrupt:
        print("\ninterrupted")
        return 130
    finally:
        print("cleanup: buzzer off, speed stop, close serial")
        with contextlib.suppress(Exception):
            proto.set_buzzer(False)
        with contextlib.suppress(Exception):
            proto.stop()
        proto.close()


def handle_drive_key(proto: XProtocolSerial, drive: DriveState, key: str, enable_drive: bool) -> None:
    if not enable_drive:
        print(f"drive key {key!r} ignored; restart with --enable-drive to send speed frames")
        return

    if key == "w":
        drive.vx_m_s = clamp(drive.vx_m_s + 0.1, -1.0, 1.0)
    elif key == "s":
        drive.vx_m_s = clamp(drive.vx_m_s - 0.1, -1.0, 1.0)
    elif key == "a":
        drive.wz_rad_s = clamp(drive.wz_rad_s + 0.3, -2.0, 2.0)
    elif key == "d":
        drive.wz_rad_s = clamp(drive.wz_rad_s - 0.3, -2.0, 2.0)
    elif key == "x":
        drive.vx_m_s = 0.0
        drive.vy_m_s = 0.0
        drive.wz_rad_s = 0.0

    proto.set_speed(drive)
    print(
        f"drive vx={drive.vx_m_s:.2f} m/s "
        f"vy={drive.vy_m_s:.2f} m/s wz={drive.wz_rad_s:.2f} rad/s"
    )


def parse_args(argv: Optional[Iterable[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Keyboard debug tool for OpenCTR/Tarkbot X-Protocol chassis features."
    )
    parser.add_argument("--port", help="serial port; default tries /dev/ttyACM0, /dev/ttyTHS1, /dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=BAUDRATE, help=f"serial baudrate, default {BAUDRATE}")
    parser.add_argument("--enable-drive", action="store_true", help="allow w/s/a/d/x to send speed frames")
    parser.add_argument("--brightness", type=int, default=128, help="initial RGB brightness 0..255")
    parser.add_argument("--brightness-step", type=int, default=16, help="brightness key step")
    parser.add_argument("--effect-speed", type=int, default=5, help="RGB effect S byte")
    parser.add_argument("--effect-period", type=int, default=5, help="RGB effect T byte")
    parser.add_argument("--verbose", action="store_true", help="print transmitted frame bytes")
    args = parser.parse_args(argv)
    args.brightness = clamp_byte(args.brightness)
    args.brightness_step = max(1, min(255, args.brightness_step))
    args.effect_speed = clamp_byte(args.effect_speed)
    args.effect_period = clamp_byte(args.effect_period)
    return args


def main() -> int:
    return run(parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
