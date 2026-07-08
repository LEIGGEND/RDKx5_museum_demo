"""Launch the standalone museum annotator GUI.

This is a thin launch file that runs the ``museum_annotator_gui`` console
script installed by the package's ``setup.py``. The GUI is intentionally
decoupled from the museum demo / navigation / selector runtime:

* It does **not** import ``rclpy`` and brings up no ROS nodes.
* It does **not** start the museum UI, navigation, stereo, or selector.
* It only consumes ``semantic_map.yaml`` and the navigation map metadata
  as read-only inputs.
* The only file it writes is ``semantic_map.yaml`` through the existing
  validator and atomic-write contract.

Example::

    ros2 launch museum_pointing_selector_gui museum_pointing_selector.launch.py
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import FindExecutable


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        ExecuteProcess(
            cmd=[FindExecutable(name='museum_annotator_gui')],
            output='screen',
            name='museum_annotator_gui_process',
        ),
    ])
