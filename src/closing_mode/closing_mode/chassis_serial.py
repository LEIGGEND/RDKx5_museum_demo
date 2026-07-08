import contextlib
import time
from dataclasses import dataclass
from typing import Optional, Sequence

try:
    import serial
except ImportError:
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


@dataclass
class DriveState:
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    wz_rad_s: float = 0.0


def clamp_byte(value: int) -> int:
    return max(0, min(255, int(value)))


def int16_be(value: int) -> list[int]:
    value = max(-32768, min(32767, int(value)))
    if value < 0:
        value = (1 << 16) + value
    return [(value >> 8) & 0xFF, value & 0xFF]


class ChassisSerial:
    """OpenCTR/Tarkbot X-Protocol serial helper for the closing mode package."""

    def __init__(self, ports=DEFAULT_PORTS, baudrate: int = BAUDRATE):
        self.ports = tuple(ports)
        self.baudrate = baudrate
        self.serial = None
        self.port = None

    @property
    def connected(self) -> bool:
        return bool(self.serial and self.serial.is_open)

    def connect(self) -> str:
        if serial is None:
            raise RuntimeError('pyserial is not installed; run: python3 -m pip install pyserial')
        if self.connected:
            return self.port
        errors = []
        for port in self.ports:
            try:
                self.serial = serial.Serial(port=port, baudrate=self.baudrate, timeout=0.1)
                self.port = port
                return port
            except Exception as exc:
                errors.append(f'{port}: {exc}')
        raise RuntimeError('failed to open serial port: ' + '; '.join(errors))

    def close(self) -> None:
        if self.serial:
            with contextlib.suppress(Exception):
                self.serial.close()
        self.serial = None
        self.port = None

    def send_frame(self, frame_id: int, data: Sequence[int] = ()) -> bytes:
        self.connect()
        payload = [int(value) & 0xFF for value in data]
        frame_len = len(payload) + 5
        frame = bytearray([HEADER[0], HEADER[1], frame_len, frame_id & 0xFF])
        frame.extend(payload)
        frame.append(sum(frame) & 0xFF)
        self.serial.write(frame)
        self.serial.flush()
        return bytes(frame)

    def set_rgb(self, mode: int, speed: int, period: int, rgb: Sequence[int]) -> None:
        r, g, b = (clamp_byte(value) for value in rgb)
        self.send_frame(ID_RGB_EFFECT, [mode, speed, period, r, g, b])

    def set_buzzer(self, enabled: bool) -> None:
        self.send_frame(ID_BUZZER, [1 if enabled else 0])

    def beep(self, duration: float) -> None:
        self.set_buzzer(True)
        time.sleep(duration)
        self.set_buzzer(False)

    def set_speed(self, drive: DriveState) -> None:
        data = []
        data.extend(int16_be(round(drive.vx_m_s * 1000.0)))
        data.extend(int16_be(round(drive.vy_m_s * 1000.0)))
        data.extend(int16_be(round(drive.wz_rad_s * 1000.0)))
        self.send_frame(ID_SPEED, data)

    def stop(self) -> None:
        self.set_speed(DriveState())

    def cleanup(self) -> None:
        with contextlib.suppress(BaseException):
            self.set_buzzer(False)
        with contextlib.suppress(BaseException):
            self.stop()
        self.close()
