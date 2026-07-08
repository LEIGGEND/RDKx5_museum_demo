from array import array
import os
import sys

_SRC_PARENT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
if _SRC_PARENT not in sys.path:
    sys.path.insert(0, _SRC_PARENT)

from museum_pointing_selector.pointing_debug_image_node import (
    _draw_overlay,
    _can_publish_frame,
    _encode_jpeg_msg,
    _image_to_mutable_frame,
    _overlay_lines,
)
from sensor_msgs.msg import Image


def test_overlay_lines_show_candidate_fields():
    color, lines = _overlay_lines(
        {
            'state': 'CANDIDATE',
            'reason': 'resolved',
            'exhibit_id': 'exhibit_001',
            'confidence': 0.91,
            'ray_origin_3d': [1.0, 2.0, 3.0],
            'ray_direction_3d': [0.1, 0.2, 0.3],
        },
        stale=False,
    )

    assert color == (0, 190, 60)
    assert 'STATE: CANDIDATE  REASON: resolved' in lines
    assert 'EXHIBIT: exhibit_001  CONF: 0.91' in lines
    assert 'ORIGIN: 1.00,2.00,3.00' in lines
    assert 'DIR: 0.10,0.20,0.30' in lines


def test_overlay_lines_show_joint_diagnostics():
    _, lines = _overlay_lines(
        {
            'state': 'NO_RESULT',
            'reason': 'no_joints',
            'confidence': 0.0,
            'raw_joint_entries': 4,
            'raw_joint_types': ['left_shoulder', 'left_elbow', 'left_wrist', 'left_hand'],
            'depth_joint_entries': 0,
            'has_depth_cache': True,
            'has_camera_info': True,
        },
        stale=False,
    )

    assert any(
        line.startswith('JOINTS RAW:4 DEPTH:0 CACHE:Y INFO:Y')
        for line in lines
    )


def test_draw_overlay_modifies_bgr_image_bytes():
    width = 320
    height = 80
    step = width * 3
    data = bytearray(width * height * 3)

    _draw_overlay(
        data,
        width,
        height,
        step,
        'bgr8',
        ((220, 40, 40), ['POINTING DEBUG', 'STATE: TF_FAILURE']),
        1,
    )

    assert any(data)
    assert data[0:3] == bytes((40, 40, 220))


def test_draw_overlay_modifies_ros_array_backed_image_data():
    width = 320
    height = 80
    step = width * 3
    data = array('B', [0]) * (width * height * 3)

    _draw_overlay(
        data,
        width,
        height,
        step,
        'bgr8',
        ((220, 40, 40), ['POINTING DEBUG', 'STATE: TF_FAILURE']),
        1,
    )

    assert any(data)
    assert data[0:3] == array('B', [40, 40, 220])


def test_can_publish_frame_limits_fps():
    assert _can_publish_frame(None, 10.0, 10.0)
    assert not _can_publish_frame(10.0, 10.05, 10.0)
    assert _can_publish_frame(10.0, 10.11, 10.0)
    assert _can_publish_frame(10.0, 10.01, 0.0)


def test_encode_jpeg_msg_returns_compressed_image():
    msg = Image()
    msg.width = 2
    msg.height = 2
    msg.encoding = 'bgr8'
    msg.step = 6
    data = bytearray([
        0, 0, 255, 0, 255, 0,
        255, 0, 0, 255, 255, 255,
    ])

    encoded = _encode_jpeg_msg(msg, data, 60)

    assert encoded is not None
    assert encoded.format == 'jpeg'
    assert list(encoded.data[:2]) == [0xFF, 0xD8]


def test_encode_jpeg_msg_supports_scaled_output():
    msg = Image()
    msg.width = 4
    msg.height = 4
    msg.encoding = 'bgr8'
    msg.step = 12
    data = bytearray([0, 0, 255] * 16)

    full_size = _encode_jpeg_msg(msg, data, 50, 1.0)
    scaled = _encode_jpeg_msg(msg, data, 50, 0.5)

    assert full_size is not None
    assert scaled is not None
    assert scaled.format == 'jpeg'
    assert list(scaled.data[:2]) == [0xFF, 0xD8]
    assert len(scaled.data) <= len(full_size.data)


def test_image_to_mutable_frame_copies_ros_array_data():
    msg = Image()
    msg.width = 2
    msg.height = 2
    msg.step = 6
    msg.data = array('B', [1, 2, 3, 4, 5, 6] * 2)

    frame = _image_to_mutable_frame(msg, 2, 2, 6)

    assert isinstance(frame, bytearray)
    assert frame[:3] == bytearray([1, 2, 3])
    frame[0] = 99
    assert msg.data[0] == 1
