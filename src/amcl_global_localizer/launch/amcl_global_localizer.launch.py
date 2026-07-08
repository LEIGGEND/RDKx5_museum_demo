from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    spin_in_place_arg = DeclareLaunchArgument(
        'spin_in_place',
        default_value='false',
        description='Rotate in place after AMCL global-localization trigger to help convergence.',
    )
    angular_speed_arg = DeclareLaunchArgument(
        'angular_speed',
        default_value='0.45',
        description='Angular speed in rad/s for the localization spin.',
    )
    spin_duration_arg = DeclareLaunchArgument(
        'spin_duration_sec',
        default_value='14.0',
        description='Spin duration in seconds for the localization sweep.',
    )
    timeout_arg = DeclareLaunchArgument(
        'timeout_sec',
        default_value='30.0',
        description='Overall timeout for one localization run.',
    )

    node = Node(
        package='amcl_global_localizer',
        executable='amcl_global_localizer',
        name='amcl_global_localizer',
        output='screen',
        parameters=[
            {
                'spin_in_place': LaunchConfiguration('spin_in_place'),
                'angular_speed': LaunchConfiguration('angular_speed'),
                'spin_duration_sec': LaunchConfiguration('spin_duration_sec'),
                'timeout_sec': LaunchConfiguration('timeout_sec'),
            }
        ],
    )

    return LaunchDescription([
        spin_in_place_arg,
        angular_speed_arg,
        spin_duration_arg,
        timeout_arg,
        node,
    ])
