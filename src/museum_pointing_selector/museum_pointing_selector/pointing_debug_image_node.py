from __future__ import annotations

import json
from collections.abc import Iterable, Mapping, MutableSequence

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String as StringMsg


DEFAULT_IMAGE_TOPIC = '/StereoNetNode/stereonet_visual'
DEFAULT_DEBUG_TOPIC = '/museum_pointing/debug'
DEFAULT_OUTPUT_TOPIC = '/museum_pointing/debug_image'
DEFAULT_JPEG_OUTPUT_TOPIC = '/museum_pointing/debug_image_jpeg'


FONT_5X7: dict[str, tuple[str, ...]] = {
    ' ': ('00000', '00000', '00000', '00000', '00000', '00000', '00000'),
    '!': ('00100', '00100', '00100', '00100', '00100', '00000', '00100'),
    '.': ('00000', '00000', '00000', '00000', '00000', '01100', '01100'),
    ',': ('00000', '00000', '00000', '00000', '00000', '01100', '01000'),
    ':': ('00000', '01100', '01100', '00000', '01100', '01100', '00000'),
    '-': ('00000', '00000', '00000', '11111', '00000', '00000', '00000'),
    '_': ('00000', '00000', '00000', '00000', '00000', '00000', '11111'),
    '/': ('00001', '00010', '00100', '01000', '10000', '00000', '00000'),
    '0': ('01110', '10001', '10011', '10101', '11001', '10001', '01110'),
    '1': ('00100', '01100', '00100', '00100', '00100', '00100', '01110'),
    '2': ('01110', '10001', '00001', '00010', '00100', '01000', '11111'),
    '3': ('11110', '00001', '00001', '01110', '00001', '00001', '11110'),
    '4': ('00010', '00110', '01010', '10010', '11111', '00010', '00010'),
    '5': ('11111', '10000', '10000', '11110', '00001', '00001', '11110'),
    '6': ('00110', '01000', '10000', '11110', '10001', '10001', '01110'),
    '7': ('11111', '00001', '00010', '00100', '01000', '01000', '01000'),
    '8': ('01110', '10001', '10001', '01110', '10001', '10001', '01110'),
    '9': ('01110', '10001', '10001', '01111', '00001', '00010', '11100'),
    'A': ('01110', '10001', '10001', '11111', '10001', '10001', '10001'),
    'B': ('11110', '10001', '10001', '11110', '10001', '10001', '11110'),
    'C': ('01110', '10001', '10000', '10000', '10000', '10001', '01110'),
    'D': ('11110', '10001', '10001', '10001', '10001', '10001', '11110'),
    'E': ('11111', '10000', '10000', '11110', '10000', '10000', '11111'),
    'F': ('11111', '10000', '10000', '11110', '10000', '10000', '10000'),
    'G': ('01110', '10001', '10000', '10111', '10001', '10001', '01111'),
    'H': ('10001', '10001', '10001', '11111', '10001', '10001', '10001'),
    'I': ('01110', '00100', '00100', '00100', '00100', '00100', '01110'),
    'J': ('00001', '00001', '00001', '00001', '10001', '10001', '01110'),
    'K': ('10001', '10010', '10100', '11000', '10100', '10010', '10001'),
    'L': ('10000', '10000', '10000', '10000', '10000', '10000', '11111'),
    'M': ('10001', '11011', '10101', '10101', '10001', '10001', '10001'),
    'N': ('10001', '11001', '10101', '10011', '10001', '10001', '10001'),
    'O': ('01110', '10001', '10001', '10001', '10001', '10001', '01110'),
    'P': ('11110', '10001', '10001', '11110', '10000', '10000', '10000'),
    'Q': ('01110', '10001', '10001', '10001', '10101', '10010', '01101'),
    'R': ('11110', '10001', '10001', '11110', '10100', '10010', '10001'),
    'S': ('01111', '10000', '10000', '01110', '00001', '00001', '11110'),
    'T': ('11111', '00100', '00100', '00100', '00100', '00100', '00100'),
    'U': ('10001', '10001', '10001', '10001', '10001', '10001', '01110'),
    'V': ('10001', '10001', '10001', '10001', '10001', '01010', '00100'),
    'W': ('10001', '10001', '10001', '10101', '10101', '10101', '01010'),
    'X': ('10001', '10001', '01010', '00100', '01010', '10001', '10001'),
    'Y': ('10001', '10001', '01010', '00100', '00100', '00100', '00100'),
    'Z': ('11111', '00001', '00010', '00100', '01000', '10000', '11111'),
}


Color = tuple[int, int, int]


class PointingDebugImageNode(Node):
    def __init__(self) -> None:
        super().__init__('pointing_debug_image')
        self.declare_parameter('image_topic', DEFAULT_IMAGE_TOPIC)
        self.declare_parameter('debug_topic', DEFAULT_DEBUG_TOPIC)
        self.declare_parameter('output_topic', DEFAULT_OUTPUT_TOPIC)
        self.declare_parameter('jpeg_output_topic', DEFAULT_JPEG_OUTPUT_TOPIC)
        self.declare_parameter('publish_raw', False)
        self.declare_parameter('publish_jpeg', True)
        self.declare_parameter('jpeg_quality', 60)
        self.declare_parameter('jpeg_scale', 1.0)
        self.declare_parameter('stale_timeout_sec', 1.5)
        self.declare_parameter('font_scale', 2)
        self.declare_parameter('max_output_fps', 10.0)

        self._latest_debug: dict[str, object] | None = None
        self._latest_debug_time_sec: float | None = None
        self._last_publish_time_sec: float | None = None

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        image_input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        image_output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._publisher = self.create_publisher(
            Image,
            str(self.get_parameter('output_topic').value),
            image_output_qos,
        )
        self._jpeg_publisher = self.create_publisher(
            CompressedImage,
            str(self.get_parameter('jpeg_output_topic').value),
            image_output_qos,
        )
        self._debug_subscription = self.create_subscription(
            StringMsg,
            str(self.get_parameter('debug_topic').value),
            self._on_debug,
            qos,
        )
        self._image_subscription = self.create_subscription(
            Image,
            str(self.get_parameter('image_topic').value),
            self._on_image,
            image_input_qos,
        )
        self.get_logger().info(
            'pointing_debug_image started (image_topic=%s, debug_topic=%s, output_topic=%s)'
            % (
                self.get_parameter('image_topic').value,
                self.get_parameter('debug_topic').value,
                self.get_parameter('output_topic').value,
            )
        )

    def _on_debug(self, msg: StringMsg) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn('Ignoring invalid pointing debug JSON: %r' % exc)
            return
        if not isinstance(payload, dict):
            self.get_logger().warn('Ignoring non-object pointing debug payload: %r' % payload)
            return
        self._latest_debug = payload
        self._latest_debug_time_sec = self._now_sec()

    def _on_image(self, msg: Image) -> None:
        encoding = str(getattr(msg, 'encoding', '')).lower()
        if encoding not in ('bgr8', 'rgb8'):
            self.get_logger().warn(
                'Unsupported debug image encoding %s; publishing input unchanged.' % encoding
            )
            self._publisher.publish(msg)
            return

        width = int(msg.width)
        height = int(msg.height)
        step = int(msg.step) if int(msg.step) > 0 else width * 3
        if width <= 0 or height <= 0 or len(msg.data) < step * height:
            return

        max_output_fps = float(self.get_parameter('max_output_fps').value)
        now_sec = self._now_sec()
        if not _can_publish_frame(self._last_publish_time_sec, now_sec, max_output_fps):
            return

        frame = _image_to_mutable_frame(msg, width, height, step)
        if frame is None:
            return
        overlay = _overlay_lines(self._latest_debug, self._is_stale())
        font_scale = max(1, int(self.get_parameter('font_scale').value))
        _draw_overlay(frame, width, height, step, encoding, overlay, font_scale)
        self._last_publish_time_sec = now_sec

        publish_raw = bool(self.get_parameter('publish_raw').value)
        if publish_raw:
            output = Image()
            output.header = msg.header
            output.height = msg.height
            output.width = msg.width
            output.encoding = msg.encoding
            output.is_bigendian = msg.is_bigendian
            output.step = msg.step
            output.data = frame
            self._publisher.publish(output)

        if bool(self.get_parameter('publish_jpeg').value):
            jpeg_msg = _encode_jpeg_msg(
                msg,
                frame,
                int(self.get_parameter('jpeg_quality').value),
                float(self.get_parameter('jpeg_scale').value),
            )
            if jpeg_msg is not None:
                self._jpeg_publisher.publish(jpeg_msg)

    def _is_stale(self) -> bool:
        if self._latest_debug_time_sec is None:
            return True
        timeout = float(self.get_parameter('stale_timeout_sec').value)
        return self._now_sec() - self._latest_debug_time_sec > max(0.1, timeout)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def _overlay_lines(payload: Mapping[str, object] | None, stale: bool) -> tuple[Color, list[str]]:
    if payload is None:
        return (128, 128, 128), ['POINTING DEBUG', 'STATE: WAITING FOR /MUSEUM_POINTING/DEBUG']

    state = str(payload.get('state') or 'UNKNOWN').upper()
    reason = str(payload.get('reason') or '-')
    confidence = _format_confidence(payload.get('confidence'))
    color = _state_color(state, stale)
    suffix = ' STALE' if stale else ''
    lines = [
        'POINTING DEBUG%s' % suffix,
        'STATE: %s  REASON: %s' % (state, reason),
    ]
    exhibit_id = payload.get('exhibit_id')
    if exhibit_id:
        lines.append('EXHIBIT: %s  CONF: %s' % (exhibit_id, confidence))
    else:
        lines.append('EXHIBIT: -  CONF: %s' % confidence)

    diagnostics = _format_joint_diagnostics(payload)
    if diagnostics:
        lines.append(diagnostics)

    ray_origin = _format_vector(payload.get('ray_origin_3d'))
    ray_direction = _format_vector(payload.get('ray_direction_3d'))
    if ray_origin:
        lines.append('ORIGIN: %s' % ray_origin)
    if ray_direction:
        lines.append('DIR: %s' % ray_direction)
    return color, lines


def _format_joint_diagnostics(payload: Mapping[str, object]) -> str | None:
    raw_count = payload.get('raw_joint_entries')
    depth_count = payload.get('depth_joint_entries')
    if raw_count is None and depth_count is None:
        return None
    has_depth = _format_bool(payload.get('has_depth_cache'))
    has_info = _format_bool(payload.get('has_camera_info'))
    raw_types = _format_type_list(payload.get('raw_joint_types'))
    return 'JOINTS RAW:%s DEPTH:%s CACHE:%s INFO:%s TYPES:%s' % (
        _format_count(raw_count),
        _format_count(depth_count),
        has_depth,
        has_info,
        raw_types,
    )


def _format_count(value: object) -> str:
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        return '-'
    try:
        return str(int(value))
    except ValueError:
        return '-'


def _format_bool(value: object) -> str:
    if isinstance(value, bool):
        return 'Y' if value else 'N'
    return '-'


def _format_type_list(value: object) -> str:
    if not isinstance(value, Iterable) or isinstance(value, (str, bytes, bytearray)):
        return '-'
    types: list[str] = []
    for item in value:
        if not isinstance(item, str):
            continue
        types.append(item)
        if len(types) == 4:
            break
    return ','.join(types) if types else '-'


def _state_color(state: str, stale: bool) -> Color:
    if stale:
        return (128, 128, 128)
    if state == 'CANDIDATE':
        return (0, 190, 60)
    if state == 'TF_FAILURE':
        return (220, 40, 40)
    if state == 'NO_RESULT':
        return (230, 150, 20)
    return (80, 130, 220)


def _format_confidence(value: object) -> str:
    if not isinstance(value, (int, float, str)):
        return '-'
    try:
        return '%.2f' % float(value)
    except (TypeError, ValueError):
        return '-'


def _format_vector(value: object) -> str | None:
    if not isinstance(value, Iterable) or isinstance(value, (str, bytes, bytearray)):
        return None
    components: list[str] = []
    for item in value:
        if not isinstance(item, (int, float, str)):
            return None
        try:
            components.append('%.2f' % float(item))
        except (TypeError, ValueError):
            return None
        if len(components) == 3:
            break
    return ','.join(components) if len(components) == 3 else None


def _draw_overlay(
    data: MutableSequence[int],
    width: int,
    height: int,
    step: int,
    encoding: str,
    overlay: tuple[Color, list[str]],
    font_scale: int,
) -> None:
    if _draw_overlay_cv(data, width, height, step, encoding, overlay, font_scale):
        return

    status_color, lines = overlay
    line_height = 7 * font_scale + 5
    banner_height = min(height, max(42, 12 + line_height * len(lines)))
    banner_width = min(width, max(260, int(width * 0.72)))

    _fill_rect(data, width, height, step, encoding, 0, 0, banner_width, banner_height, (0, 0, 0))
    _fill_rect(data, width, height, step, encoding, 0, 0, min(10, width), banner_height, status_color)
    y = 8
    for line in lines:
        _draw_text(data, width, height, step, encoding, 18, y, line.upper(), (255, 255, 255), font_scale)
        y += line_height


def _image_to_mutable_frame(msg: Image, width: int, height: int, step: int) -> bytearray:
    return bytearray(memoryview(msg.data)[:step * height])


def _draw_overlay_cv(
    data: MutableSequence[int],
    width: int,
    height: int,
    step: int,
    encoding: str,
    overlay: tuple[Color, list[str]],
    font_scale: int,
) -> bool:
    if width <= 0 or height <= 0 or step < width * 3 or len(data) < step * height:
        return False
    try:
        raw = np.frombuffer(data, dtype=np.uint8)
        if step == width * 3:
            image = raw[:height * step].reshape((height, width, 3))
        else:
            image = raw[:height * step].reshape((height, step))[:, :width * 3].reshape((height, width, 3))
    except (BufferError, TypeError, ValueError):
        return False

    status_color, lines = overlay
    cv_scale = max(0.45, 0.45 * max(1, int(font_scale)))
    thickness = max(1, int(font_scale))
    line_height = int(18 * max(1, int(font_scale)))
    banner_height = min(height, max(42, 14 + line_height * len(lines)))
    banner_width = min(width, max(260, int(width * 0.72)))
    status_bgr = _encode_color(status_color, encoding)
    text_bgr = _encode_color((255, 255, 255), encoding)

    cv2.rectangle(image, (0, 0), (banner_width, banner_height), _encode_color((0, 0, 0), encoding), -1)
    cv2.rectangle(image, (0, 0), (min(10, width), banner_height), status_bgr, -1)
    y = 22
    for line in lines:
        cv2.putText(
            image,
            line.upper(),
            (18, min(height - 4, y)),
            cv2.FONT_HERSHEY_SIMPLEX,
            cv_scale,
            text_bgr,
            thickness,
            cv2.LINE_AA,
        )
        y += line_height
        if y >= height:
            break
    return True


def _fill_rect(
    data: MutableSequence[int],
    width: int,
    height: int,
    step: int,
    encoding: str,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    color: Color,
) -> None:
    x0 = max(0, min(width, x0))
    x1 = max(0, min(width, x1))
    y0 = max(0, min(height, y0))
    y1 = max(0, min(height, y1))
    encoded = _encode_color(color, encoding)
    row_bytes = bytes(encoded) * (x1 - x0)
    for y in range(y0, y1):
        row = y * step
        start = row + x0 * 3
        _write_span(data, start, row_bytes)


def _draw_text(
    data: MutableSequence[int],
    width: int,
    height: int,
    step: int,
    encoding: str,
    x: int,
    y: int,
    text: str,
    color: Color,
    scale: int,
) -> None:
    cursor_x = x
    for char in text:
        glyph = FONT_5X7.get(char, FONT_5X7[' '])
        _draw_glyph(data, width, height, step, encoding, cursor_x, y, glyph, color, scale)
        cursor_x += 6 * scale
        if cursor_x >= width - 5 * scale:
            return


def _draw_glyph(
    data: MutableSequence[int],
    width: int,
    height: int,
    step: int,
    encoding: str,
    x: int,
    y: int,
    glyph: tuple[str, ...],
    color: Color,
    scale: int,
) -> None:
    encoded = _encode_color(color, encoding)
    for row_index, row in enumerate(glyph):
        for col_index, pixel in enumerate(row):
            if pixel != '1':
                continue
            px0 = x + col_index * scale
            py0 = y + row_index * scale
            for dy in range(scale):
                py = py0 + dy
                if py < 0 or py >= height:
                    continue
                row_offset = py * step
                for dx in range(scale):
                    px = px0 + dx
                    if px < 0 or px >= width:
                        continue
                    offset = row_offset + px * 3
                    _write_pixel(data, offset, encoded)


def _write_pixel(data: MutableSequence[int], offset: int, encoded: Color) -> None:
    data[offset] = encoded[0]
    data[offset + 1] = encoded[1]
    data[offset + 2] = encoded[2]


def _write_span(data: MutableSequence[int], offset: int, values: bytes) -> None:
    try:
        data[offset:offset + len(values)] = values
    except TypeError:
        for index, value in enumerate(values):
            data[offset + index] = value


def _can_publish_frame(
    last_publish_time_sec: float | None,
    now_sec: float,
    max_output_fps: float,
) -> bool:
    if not max_output_fps or max_output_fps <= 0.0:
        return True
    if last_publish_time_sec is None:
        return True
    return (now_sec - last_publish_time_sec) >= (1.0 / max_output_fps)


def _encode_jpeg_msg(
    msg: Image,
    data: bytes | bytearray,
    quality: int,
    scale: float = 1.0,
) -> CompressedImage | None:
    width = int(msg.width)
    height = int(msg.height)
    step = int(msg.step) if int(msg.step) > 0 else width * 3
    if width <= 0 or height <= 0 or len(data) < step * height:
        return None
    encoding = str(msg.encoding).lower()
    if encoding not in ('bgr8', 'rgb8'):
        return None
    row_bytes = width * 3
    raw = np.frombuffer(data, dtype=np.uint8)
    if step == row_bytes:
        image = raw[:height * row_bytes].reshape((height, width, 3))
    else:
        image = raw[:height * step].reshape((height, step))[:, :row_bytes].reshape((height, width, 3))
    bgr_image = image if encoding == 'bgr8' else cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if 0.0 < scale < 1.0:
        scaled_width = max(1, int(width * scale))
        scaled_height = max(1, int(height * scale))
        bgr_image = cv2.resize(bgr_image, (scaled_width, scaled_height), interpolation=cv2.INTER_AREA)
    clamped_quality = max(1, min(100, int(quality)))
    ok, encoded = cv2.imencode('.jpg', bgr_image, [int(cv2.IMWRITE_JPEG_QUALITY), clamped_quality])
    if not ok:
        return None
    out = CompressedImage()
    out.header = msg.header
    out.format = 'jpeg'
    out.data = encoded.tobytes()
    return out


def _encode_color(color: Color, encoding: str) -> Color:
    red, green, blue = color
    if encoding == 'bgr8':
        return (blue, green, red)
    return (red, green, blue)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PointingDebugImageNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
