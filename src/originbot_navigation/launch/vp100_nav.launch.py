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
    amcl_global_localizer_dir = get_package_share_directory('amcl_global_localizer')
    dynamic_obstacle_avoidance_dir = get_package_share_directory('dynamic_obstacle_avoidance')

    start_robot = LaunchConfiguration('start_robot')
    start_lidar = LaunchConfiguration('start_lidar')
    start_rviz = LaunchConfiguration('start_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    vp100_params_file = LaunchConfiguration('vp100_params_file')
    rviz_config_file = LaunchConfiguration('rviz_config_file')
    map_yaml_file = LaunchConfiguration('map')
    nav2_params_file = LaunchConfiguration('params_file')
    start_amcl_global_localizer = LaunchConfiguration('start_amcl_global_localizer')
    enable_collision_monitor = LaunchConfiguration('enable_collision_monitor')
    collision_monitor_params_file = LaunchConfiguration('collision_monitor_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('start_robot', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'vp100_params_file',
            default_value=os.path.join(vp100_share_dir, 'params', 'vp100.yaml'),
        ),
        DeclareLaunchArgument(
            'rviz_config_file',
            default_value=os.path.join(originbot_navigation_dir, 'config', 'vp100_slam.rviz'),
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(originbot_navigation_dir, 'maps', 'museum_map_v5.yaml'),
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(originbot_navigation_dir, 'param', 'originbot_nav2.yaml'),
        ),
        DeclareLaunchArgument(
            'start_amcl_global_localizer',
            default_value='true',
            description=(
                'Launch the amcl_global_localizer helper so /amcl_global_localizer/{localize,state} '
                'are reachable from the navigation manager.'
            ),
        ),
        DeclareLaunchArgument(
            'enable_collision_monitor',
            default_value='false',
            description='Start nav2_collision_monitor as a switchable scan-based safety layer.',
        ),
        DeclareLaunchArgument(
            'collision_monitor_params_file',
            default_value=os.path.join(
                dynamic_obstacle_avoidance_dir,
                'config',
                'collision_monitor_params.yaml',
            ),
            description='Path to the collision monitor parameters file.',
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
                '/launch/nav_bringup.launch.py',
            ]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'map': map_yaml_file,
                'params_file': nav2_params_file,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                amcl_global_localizer_dir,
                '/launch/amcl_global_localizer.launch.py',
            ]),
            condition=IfCondition(start_amcl_global_localizer),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                dynamic_obstacle_avoidance_dir,
                '/launch/dynamic_obstacle_avoidance.launch.py',
            ]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': collision_monitor_params_file,
            }.items(),
            condition=IfCondition(enable_collision_monitor),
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
