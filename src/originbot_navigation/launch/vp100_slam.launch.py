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
    vp100_share_dir = get_package_share_directory('vp100_ros2')

    start_robot = LaunchConfiguration('start_robot')
    start_lidar = LaunchConfiguration('start_lidar')
    start_rviz = LaunchConfiguration('start_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    vp100_params_file = LaunchConfiguration('vp100_params_file')
    rviz_config_file = LaunchConfiguration('rviz_config_file')

    return LaunchDescription([
        DeclareLaunchArgument('start_robot', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'vp100_params_file',
            default_value=os.path.join(vp100_share_dir, 'params', 'vp100.yaml'),
        ),
        DeclareLaunchArgument(
            'rviz_config_file',
            default_value=os.path.join(originbot_navigation_dir, 'config', 'vp100_slam.rviz'),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                get_package_share_directory('tarkbot_robot'),
                '/launch/robot.launch.py',
            ]),
            condition=IfCondition(start_robot),
            launch_arguments={'pub_odom_tf': 'true'}.items(),
        ),
        Node(
            package='vp100_ros2',
            executable='vp100_ros2_node',
            name='vp100_ros2_node',
            output='screen',
            parameters=[vp100_params_file],
            condition=IfCondition(start_lidar),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_laser_link',
            arguments=['0.001', '0.015', '0.465', '-1.57079632679', '0', '0', 'base_footprint', 'laser_link'],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                originbot_navigation_dir,
                '/launch/cartographer.launch.py',
            ]),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(start_rviz),
        ),
    ])
