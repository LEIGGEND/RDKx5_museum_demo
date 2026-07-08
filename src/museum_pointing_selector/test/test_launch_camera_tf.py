from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext


_LAUNCH_FILE = (
    Path(__file__).resolve().parents[1]
    / 'launch'
    / 'museum_pointing_selector.launch.py'
)
_SPEC = importlib.util.spec_from_file_location(
    'museum_pointing_selector_launch',
    _LAUNCH_FILE,
)
assert _SPEC is not None and _SPEC.loader is not None
launch_module = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(launch_module)


def _make_context(camera_frame: str = 'camera_optical_frame') -> LaunchContext:
    context = LaunchContext()
    context.launch_configurations['camera_frame'] = camera_frame
    context.launch_configurations['base_footprint_to_base_link_xyz'] = '0 0 0'
    context.launch_configurations['base_footprint_to_base_link_ypr'] = '0 0 0'
    context.launch_configurations['base_link_to_camera_link_xyz'] = '0.132 0 0.30'
    context.launch_configurations['base_link_to_camera_link_ypr'] = '0 -30 0'
    context.launch_configurations['camera_link_to_camera_frame_xyz'] = '0 0 0'
    context.launch_configurations['camera_link_to_camera_frame_ypr'] = '-90 0 -90'
    return context


def _node_arguments(node) -> list[str]:
    return list(getattr(node, '_Node__arguments'))


def test_base_link_to_camera_link_tf_keeps_camera_link_child() -> None:
    node = launch_module._build_base_link_to_camera_link_tf_node(_make_context())[0]
    assert _node_arguments(node)[-2:] == ['--child-frame-id', 'camera_link']


def test_camera_link_to_camera_frame_tf_skips_identity_frame() -> None:
    nodes = launch_module._build_camera_link_to_camera_frame_tf_node(
        _make_context(camera_frame='camera_link')
    )
    assert nodes == []


def test_camera_link_to_camera_frame_tf_bridges_optical_frame() -> None:
    node = launch_module._build_camera_link_to_camera_frame_tf_node(_make_context())[0]
    assert _node_arguments(node)[-4:] == [
        '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'
    ]
    assert '-1.5707963267948966' in _node_arguments(node)
