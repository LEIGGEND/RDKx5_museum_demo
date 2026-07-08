import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_dir = get_package_share_directory('dynamic_obstacle_avoidance')
    collision_monitor_dir = get_package_share_directory('nav2_collision_monitor')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(package_dir, 'config', 'collision_monitor_params.yaml'),
            description='Full path to the dynamic obstacle avoidance params file.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                collision_monitor_dir,
                '/launch/collision_monitor_node.launch.py',
            ]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': params_file,
            }.items(),
        ),
    ])
