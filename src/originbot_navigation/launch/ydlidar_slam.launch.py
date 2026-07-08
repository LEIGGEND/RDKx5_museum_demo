import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    originbot_navigation_dir = get_package_share_directory('originbot_navigation')
    ydlidar_params_file = LaunchConfiguration(
        'ydlidar_params_file',
        default=os.path.join(originbot_navigation_dir, 'param', 'ydlidar.yaml'),
    )
    start_robot = LaunchConfiguration('start_robot', default='true')
    start_lidar = LaunchConfiguration('start_lidar', default='true')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('start_robot', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('ydlidar_params_file', default_value=ydlidar_params_file),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                get_package_share_directory('tarkbot_robot'),
                '/launch/robot.launch.py',
            ]),
            condition=IfCondition(start_robot),
            launch_arguments={'pub_odom_tf': 'true'}.items(),
        ),
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            parameters=[ydlidar_params_file],
            condition=IfCondition(start_lidar),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_laser_link',
            arguments=['0', '0', '0.02', '0', '0', '0', 'base_footprint', 'laser_link'],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                originbot_navigation_dir,
                '/launch/cartographer.launch.py',
            ]),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
    ])
