import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('closing_mode'), 'config', 'closing_mode.yaml'
    )
    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=config,
        description='Closing mode config file',
    )
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyACM0',
        description='STM32 serial port',
    )
    enable_drive_arg = DeclareLaunchArgument(
        'enable_drive',
        default_value='true',
        description='Enable motion control commands',
    )
    node = Node(
        package='closing_mode',
        executable='closing_mode_node',
        name='closing_mode_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'serial_port': LaunchConfiguration('serial_port'),
                'enable_drive': LaunchConfiguration('enable_drive'),
            },
        ],
    )
    return LaunchDescription([config_arg, serial_port_arg, enable_drive_arg, node])
