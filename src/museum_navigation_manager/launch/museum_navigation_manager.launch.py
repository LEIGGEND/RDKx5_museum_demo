from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    museum_guide_share = get_package_share_directory('museum_guide')
    pointing_share = get_package_share_directory('museum_pointing_selector')

    guide_config_file = LaunchConfiguration('guide_config_file')
    semantic_map_file = LaunchConfiguration('semantic_map_file')
    executor_type = LaunchConfiguration('executor_type')
    nav_share_dir = LaunchConfiguration('nav_share_dir')
    guide_tts_busy_topic = LaunchConfiguration('guide_tts_busy_topic')
    guide_dialog_active_topic = LaunchConfiguration('guide_dialog_active_topic')
    arrival_event_topic = LaunchConfiguration('arrival_event_topic')
    soft_arrival_xy_tolerance = LaunchConfiguration('soft_arrival_xy_tolerance')
    auto_resume_on_tts_idle = LaunchConfiguration('auto_resume_on_tts_idle')
    # `node_name` is the ROS node name; the touch panel passes a per-session
    # unique value (e.g. ``museum_navigation_manager_<pid>``) so two panel
    # sessions cannot register a duplicate node in the same ROS graph.
    node_name = LaunchConfiguration('node_name')

    return LaunchDescription([
        DeclareLaunchArgument(
            'guide_config_file',
            default_value=f'{museum_guide_share}/config/museum_guide.yaml',
        ),
        DeclareLaunchArgument(
            'semantic_map_file',
            default_value=f'{pointing_share}/config/semantic_map_museum_map_v5.yaml',
        ),
        DeclareLaunchArgument('executor_type', default_value='mock'),
        DeclareLaunchArgument('nav_share_dir', default_value='auto'),
        DeclareLaunchArgument('guide_tts_busy_topic', default_value='/museum_guide/tts_busy'),
        DeclareLaunchArgument('guide_dialog_active_topic', default_value='/museum_guide/dialog_active'),
        DeclareLaunchArgument('arrival_event_topic', default_value='/museum_navigation/arrival_event'),
        DeclareLaunchArgument('soft_arrival_xy_tolerance', default_value='0.35'),
        DeclareLaunchArgument('auto_resume_on_tts_idle', default_value='true'),
        DeclareLaunchArgument('node_name', default_value='museum_navigation_manager'),
        Node(
            package='museum_navigation_manager',
            executable='museum_navigation_manager',
            name=node_name,
            output='screen',
            parameters=[{
                'guide_config_file': guide_config_file,
                'semantic_map_file': semantic_map_file,
                'executor_type': executor_type,
                'nav_share_dir': nav_share_dir,
                'guide_tts_busy_topic': guide_tts_busy_topic,
                'guide_dialog_active_topic': guide_dialog_active_topic,
                'arrival_event_topic': arrival_event_topic,
                'soft_arrival_xy_tolerance': soft_arrival_xy_tolerance,
                'auto_resume_on_tts_idle': auto_resume_on_tts_idle,
            }],
        ),
        Node(
            package='museum_navigation_manager',
            executable='museum_debug_status',
            name='museum_debug_status',
            output='screen',
        ),
        Node(
            package='museum_navigation_manager',
            executable='museum_semantic_map_markers',
            name='museum_semantic_map_markers',
            output='screen',
            parameters=[{
                'semantic_map_file': semantic_map_file,
            }],
        ),
    ])
