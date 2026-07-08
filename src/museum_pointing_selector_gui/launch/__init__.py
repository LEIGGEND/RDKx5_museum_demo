"""Launch the standalone museum annotator GUI.

This is a thin launch file that simply runs the ``museum_annotator_gui``
console script installed by the package's ``setup.py``. It is intentionally
decoupled from the museum demo / navigation / selector runtime; the GUI
consumes ``semantic_map.yaml`` and the navigation map metadata as read-only
inputs and writes only to ``semantic_map.yaml`` via the existing validator
and atomic-write contract.

Example::

    ros2 launch museum_pointing_selector_gui museum_pointing_selector.launch.py
    # or with overrides
    ros2 launch museum_pointing_selector_gui museum_pointing_selector.launch.py \\
        semantic_map:=/path/to/semantic_map.yaml \\
        fullscreen:=true
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                FindExecutable(name='museum_annotator_gui'),
                '--schema',
                LaunchConfiguration('schema'),
            ],
            output='screen',
            name='museum_annotator_gui_process',
        ),
    ])
