import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('person_follower')
    default_config = os.path.join(package_share, 'config', 'person_follower.yaml')
    mono2d_prefix = get_package_prefix('mono2d_body_detection')
    default_model = os.path.join(
        mono2d_prefix,
        'lib',
        'mono2d_body_detection',
        'config',
        'multitask_body_head_face_hand_kps_960x544.hbm',
    )

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to person_follower parameter file',
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/image',
        description='Existing raw sensor_msgs/msg/Image topic for body detection',
    )
    image_width_arg = DeclareLaunchArgument(
        'image_width',
        default_value='800.0',
        description='Follower control image width',
    )
    image_height_arg = DeclareLaunchArgument(
        'image_height',
        default_value='600.0',
        description='Follower control image height',
    )
    model_arg = DeclareLaunchArgument(
        'kps_model_file_name',
        default_value=default_model,
        description='Absolute path to mono2d body detection model',
    )
    detection_topic_arg = DeclareLaunchArgument(
        'detection_topic',
        default_value='/hobot_mono2d_body_detection',
        description='mono2d body AI message publish topic',
    )

    mono2d_body_det_node = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        output='screen',
        parameters=[
            {'model_file_name': LaunchConfiguration('kps_model_file_name')},
            {'model_type': 0},
            {'is_shared_mem_sub': 0},
            {'ros_img_topic_name': LaunchConfiguration('image_topic')},
            {'ai_msg_pub_topic_name': LaunchConfiguration('detection_topic')},
        ],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    follower_node = Node(
        package='person_follower',
        executable='person_follower',
        name='person_follower',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'detection_topic': LaunchConfiguration('detection_topic'),
                'image_width': ParameterValue(
                    LaunchConfiguration('image_width'), value_type=float
                ),
                'image_height': ParameterValue(
                    LaunchConfiguration('image_height'), value_type=float
                ),
            },
        ],
    )

    return LaunchDescription([
        config_arg,
        image_topic_arg,
        image_width_arg,
        image_height_arg,
        model_arg,
        detection_topic_arg,
        mono2d_body_det_node,
        follower_node,
    ])
