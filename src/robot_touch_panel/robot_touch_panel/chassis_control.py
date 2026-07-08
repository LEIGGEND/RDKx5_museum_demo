import contextlib
import os
import signal
import subprocess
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


def scale_rgb(rgb: Sequence[int], brightness: int) -> tuple[int, int, int]:
    brightness = clamp_byte(brightness)
    return tuple(clamp_byte(channel * brightness // 255) for channel in rgb)


class ChassisSerial:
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
            raise RuntimeError("pyserial is not installed; run: python3 -m pip install pyserial")
        if self.connected:
            return self.port
        errors = []
        for port in self.ports:
            try:
                self.serial = serial.Serial(port=port, baudrate=self.baudrate, timeout=0.1)
                self.port = port
                return port
            except Exception as exc:
                errors.append(f"{port}: {exc}")
        raise RuntimeError("failed to open serial port: " + "; ".join(errors))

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

    def save_rgb(self) -> None:
        self.send_frame(ID_RGB_SAVE)

    def set_buzzer(self, enabled: bool) -> None:
        self.send_frame(ID_BUZZER, [1 if enabled else 0])

    def beep(self, duration: float, repeat: int = 1) -> None:
        for index in range(repeat):
            self.set_buzzer(True)
            time.sleep(duration)
            self.set_buzzer(False)
            if index + 1 < repeat:
                time.sleep(0.12)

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

    def cleanup(self) -> None:
        with contextlib.suppress(Exception):
            self.set_buzzer(False)
        with contextlib.suppress(Exception):
            self.stop()
        self.close()


class ProcessHandle:
    def __init__(self, name: str = "process"):
        self.name = name
        self.process: Optional[subprocess.Popen] = None
        self.log_path = f"/tmp/robot_touch_panel_{name}.log"
        self.last_error = ""

    @property
    def running(self) -> bool:
        return bool(self.process and self.process.poll() is None)

    def log_tail(self, max_chars: int = 900) -> str:
        if not self.log_path or not os.path.exists(self.log_path):
            return ""
        with open(self.log_path, "rb") as log_file:
            log_file.seek(0, os.SEEK_END)
            size = log_file.tell()
            log_file.seek(max(0, size - max_chars))
            return log_file.read().decode(errors="replace").strip()

    def run_command(self, command: str, timeout_sec: float = 12.0) -> int:
        with open(self.log_path, "ab", buffering=0) as log_file:
            started_at = time.strftime("%Y-%m-%d %H:%M:%S")
            log_file.write(f"\n--- {started_at} run {self.name} command ---\n$ {command}\n".encode())
            try:
                completed = subprocess.run(
                    ["bash", "-lc", command],
                    stdout=log_file,
                    stderr=subprocess.STDOUT,
                    timeout=timeout_sec,
                    check=False,
                )
                return completed.returncode
            except subprocess.TimeoutExpired:
                log_file.write(f"command timed out after {timeout_sec:.1f}s\n".encode())
                return 124

    def start(self, command: str, startup_wait_sec: float = 0.8) -> bool:
        if self.running:
            self.last_error = f"{self.name} is already running"
            return False
        self.last_error = ""
        with open(self.log_path, "ab", buffering=0) as log_file:
            started_at = time.strftime("%Y-%m-%d %H:%M:%S")
            log_file.write(f"\n--- {started_at} start {self.name} ---\n$ {command}\n".encode())
            self.process = subprocess.Popen(
                ["bash", "-lc", command],
                stdout=log_file,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        if startup_wait_sec > 0:
            time.sleep(startup_wait_sec)
            exit_code = self.process.poll()
            if exit_code is not None:
                self.last_error = f"{self.name} exited with code {exit_code}: {self.log_tail()}"
                self.process = None
                return False
        return True

    def stop(self) -> bool:
        if not self.running:
            self.process = None
            return False
        pid = self.process.pid
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pid, signal.SIGTERM)
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(pid, signal.SIGKILL)
            self.process.wait(timeout=2)
        self.process = None
        return True
