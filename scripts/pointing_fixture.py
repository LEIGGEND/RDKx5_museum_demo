#!/usr/bin/env python3
from __future__ import annotations

import argparse
import copy
import json
import sys
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


DEFAULT_LEFT_IMAGE_TOPIC = '/StereoNetNode/rectify_left_image'
DEFAULT_DEPTH_TOPIC = '/StereoNetNode/stereonet_depth'
DEFAULT_CAMERA_INFO_TOPIC = '/StereoNetNode/rectify_left_image/camera_info'
DEFAULT_FIXTURE_DIR = '/tmp/pointing_fixture'


def _sensor_qos(reliability: ReliabilityPolicy = ReliabilityPolicy.BEST_EFFORT) -> QoSProfile:
    return QoSProfile(depth=10, reliability=reliability)


def _parse_reliability(value: str) -> ReliabilityPolicy:
    normalized = str(value).strip().lower()
    if normalized == 'reliable':
        return ReliabilityPolicy.RELIABLE
    if normalized == 'best_effort':
        return ReliabilityPolicy.BEST_EFFORT
    raise ValueError(f'unsupported reliability policy: {value!r}')


def _ensure_directory(path: Path) -> None:
    path.mkdir(parents=True, exist_ok=True)


def _write_json(path: Path, payload: dict) -> None:
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding='utf-8')


def _read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding='utf-8'))


def _stamp_to_dict(stamp) -> dict:
    return {
        'sec': int(getattr(stamp, 'sec', 0)),
        'nanosec': int(getattr(stamp, 'nanosec', 0)),
    }


def _image_metadata(msg: Image) -> dict:
    return {
        'frame_id': str(getattr(msg.header, 'frame_id', '')),
        'stamp': _stamp_to_dict(getattr(msg.header, 'stamp', None)),
        'height': int(getattr(msg, 'height', 0)),
        'width': int(getattr(msg, 'width', 0)),
        'encoding': str(getattr(msg, 'encoding', '')),
        'is_bigendian': int(getattr(msg, 'is_bigendian', 0)),
        'step': int(getattr(msg, 'step', 0)),
    }


def _save_image_message(prefix: str, msg: Image, output_dir: Path) -> None:
    _write_json(output_dir / f'{prefix}.json', _image_metadata(msg))
    (output_dir / f'{prefix}.bin').write_bytes(bytes(getattr(msg, 'data', b'')))


def _load_image_message(prefix: str, input_dir: Path) -> Image:
    metadata = _read_json(input_dir / f'{prefix}.json')
    msg = Image()
    msg.header.frame_id = metadata['frame_id']
    msg.height = int(metadata['height'])
    msg.width = int(metadata['width'])
    msg.encoding = metadata['encoding']
    msg.is_bigendian = int(metadata['is_bigendian'])
    msg.step = int(metadata['step'])
    msg.data = list((input_dir / f'{prefix}.bin').read_bytes())
    return msg


def _camera_info_to_dict(msg: CameraInfo) -> dict:
    return {
        'frame_id': str(getattr(msg.header, 'frame_id', '')),
        'stamp': _stamp_to_dict(getattr(msg.header, 'stamp', None)),
        'height': int(getattr(msg, 'height', 0)),
        'width': int(getattr(msg, 'width', 0)),
        'distortion_model': str(getattr(msg, 'distortion_model', '')),
        'd': [float(value) for value in getattr(msg, 'd', [])],
        'k': [float(value) for value in getattr(msg, 'k', [])],
        'r': [float(value) for value in getattr(msg, 'r', [])],
        'p': [float(value) for value in getattr(msg, 'p', [])],
        'binning_x': int(getattr(msg, 'binning_x', 0)),
        'binning_y': int(getattr(msg, 'binning_y', 0)),
        'roi': {
            'x_offset': int(getattr(getattr(msg, 'roi', None), 'x_offset', 0)),
            'y_offset': int(getattr(getattr(msg, 'roi', None), 'y_offset', 0)),
            'height': int(getattr(getattr(msg, 'roi', None), 'height', 0)),
            'width': int(getattr(getattr(msg, 'roi', None), 'width', 0)),
            'do_rectify': bool(getattr(getattr(msg, 'roi', None), 'do_rectify', False)),
        },
    }


def _save_camera_info(msg: CameraInfo, output_dir: Path) -> None:
    _write_json(output_dir / 'camera_info.json', _camera_info_to_dict(msg))


def _load_camera_info(input_dir: Path) -> CameraInfo:
    payload = _read_json(input_dir / 'camera_info.json')
    msg = CameraInfo()
    msg.header.frame_id = payload['frame_id']
    msg.height = int(payload['height'])
    msg.width = int(payload['width'])
    msg.distortion_model = payload['distortion_model']
    msg.d = payload['d']
    msg.k = payload['k']
    msg.r = payload['r']
    msg.p = payload['p']
    msg.binning_x = int(payload['binning_x'])
    msg.binning_y = int(payload['binning_y'])
    msg.roi.x_offset = int(payload['roi']['x_offset'])
    msg.roi.y_offset = int(payload['roi']['y_offset'])
    msg.roi.height = int(payload['roi']['height'])
    msg.roi.width = int(payload['roi']['width'])
    msg.roi.do_rectify = bool(payload['roi']['do_rectify'])
    return msg


class FixtureCaptureNode(Node):
    def __init__(self, left_image_topic: str, depth_topic: str, camera_info_topic: str) -> None:
        super().__init__('pointing_fixture_capture')
        self.left_image: Optional[Image] = None
        self.depth_image: Optional[Image] = None
        self.camera_info: Optional[CameraInfo] = None
        qos = _sensor_qos()
        self.create_subscription(Image, left_image_topic, self._on_left_image, qos)
        self.create_subscription(Image, depth_topic, self._on_depth_image, qos)
        self.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, qos)

    def complete(self) -> bool:
        return self.left_image is not None and self.depth_image is not None and self.camera_info is not None

    def _on_left_image(self, msg: Image) -> None:
        if self.left_image is None:
            self.left_image = copy.deepcopy(msg)

    def _on_depth_image(self, msg: Image) -> None:
        if self.depth_image is None:
            self.depth_image = copy.deepcopy(msg)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if self.camera_info is None:
            self.camera_info = copy.deepcopy(msg)


class FixtureReplayNode(Node):
    def __init__(
        self,
        left_image: Image,
        depth_image: Image,
        camera_info: CameraInfo,
        *,
        left_image_topic: str,
        depth_topic: str,
        camera_info_topic: str,
        fps: float,
        reliability: ReliabilityPolicy,
    ) -> None:
        super().__init__('pointing_fixture_replay')
        self.left_image = left_image
        self.depth_image = depth_image
        self.camera_info = camera_info
        qos = _sensor_qos(reliability)
        self.left_image_publisher = self.create_publisher(Image, left_image_topic, qos)
        self.depth_publisher = self.create_publisher(Image, depth_topic, qos)
        self.camera_info_publisher = self.create_publisher(CameraInfo, camera_info_topic, qos)
        self.create_timer(max(0.05, 1.0 / max(fps, 0.1)), self._publish_once)

    def _publish_once(self) -> None:
        stamp = self.get_clock().now().to_msg()
        left_image = copy.deepcopy(self.left_image)
        depth_image = copy.deepcopy(self.depth_image)
        camera_info = copy.deepcopy(self.camera_info)
        left_image.header.stamp = stamp
        depth_image.header.stamp = stamp
        camera_info.header.stamp = stamp
        self.camera_info_publisher.publish(camera_info)
        self.depth_publisher.publish(depth_image)
        self.left_image_publisher.publish(left_image)


def _capture_fixture(args: argparse.Namespace) -> int:
    output_dir = Path(args.output_dir).resolve()
    _ensure_directory(output_dir)
    rclpy.init()
    node = FixtureCaptureNode(args.left_image_topic, args.depth_topic, args.camera_info_topic)
    deadline = time.monotonic() + max(args.timeout_sec, 1.0)
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.complete():
                break
        if not node.complete():
            missing = []
            if node.left_image is None:
                missing.append('left_image')
            if node.depth_image is None:
                missing.append('depth_image')
            if node.camera_info is None:
                missing.append('camera_info')
            raise RuntimeError(f'timed out waiting for fixture topics: {", ".join(missing)}')
        _save_image_message('left_image', node.left_image, output_dir)
        _save_image_message('depth_image', node.depth_image, output_dir)
        _save_camera_info(node.camera_info, output_dir)
        _write_json(
            output_dir / 'fixture_manifest.json',
            {
                'left_image_topic': args.left_image_topic,
                'depth_topic': args.depth_topic,
                'camera_info_topic': args.camera_info_topic,
                'captured_at_unix_sec': time.time(),
            },
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(f'fixture saved to {output_dir}')
    return 0


def _replay_fixture(args: argparse.Namespace) -> int:
    input_dir = Path(args.input_dir).resolve()
    left_image = _load_image_message('left_image', input_dir)
    depth_image = _load_image_message('depth_image', input_dir)
    camera_info = _load_camera_info(input_dir)
    rclpy.init()
    node = FixtureReplayNode(
        left_image,
        depth_image,
        camera_info,
        left_image_topic=args.left_image_topic,
        depth_topic=args.depth_topic,
        camera_info_topic=args.camera_info_topic,
        fps=args.fps,
        reliability=_parse_reliability(args.qos_reliability),
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog='pointing_fixture.py')
    subparsers = parser.add_subparsers(dest='command', required=True)

    capture = subparsers.add_parser('capture')
    capture.add_argument('--output-dir', default=DEFAULT_FIXTURE_DIR)
    capture.add_argument('--left-image-topic', default=DEFAULT_LEFT_IMAGE_TOPIC)
    capture.add_argument('--depth-topic', default=DEFAULT_DEPTH_TOPIC)
    capture.add_argument('--camera-info-topic', default=DEFAULT_CAMERA_INFO_TOPIC)
    capture.add_argument('--timeout-sec', type=float, default=15.0)
    capture.set_defaults(handler=_capture_fixture)

    replay = subparsers.add_parser('replay')
    replay.add_argument('--input-dir', default=DEFAULT_FIXTURE_DIR)
    replay.add_argument('--left-image-topic', default=DEFAULT_LEFT_IMAGE_TOPIC)
    replay.add_argument('--depth-topic', default=DEFAULT_DEPTH_TOPIC)
    replay.add_argument('--camera-info-topic', default=DEFAULT_CAMERA_INFO_TOPIC)
    replay.add_argument('--fps', type=float, default=5.0)
    replay.add_argument('--qos-reliability', choices=('best_effort', 'reliable'), default='best_effort')
    replay.set_defaults(handler=_replay_fixture)

    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    return int(args.handler(args))


if __name__ == '__main__':
    sys.exit(main())
