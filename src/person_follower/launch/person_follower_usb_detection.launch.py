import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    usb_device_arg = DeclareLaunchArgument(
        'usb_video_device',
        default_value='/dev/video0',
        description='USB camera device for body detection',
    )
    start_camera_arg = DeclareLaunchArgument(
        'start_camera',
        default_value='true',
        description='Start hobot_usb_cam, or use an existing /image publisher',
    )
    image_width_arg = DeclareLaunchArgument(
        'image_width',
        default_value='800',
        description='USB camera image width and follower control width',
    )
    image_height_arg = DeclareLaunchArgument(
        'image_height',
        default_value='600',
        description='USB camera image height and follower control height',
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

    shared_mem_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_shm'),
                'launch',
                'hobot_shm.launch.py',
            )
        )
    )

    usb_cam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_usb_cam'),
                'launch',
                'hobot_usb_cam.launch.py',
            )
        ),
        launch_arguments={
            'usb_image_width': LaunchConfiguration('image_width'),
            'usb_image_height': LaunchConfiguration('image_height'),
            'usb_video_device': LaunchConfiguration('usb_video_device'),
            'usb_pixel_format': 'mjpeg',
            'usb_zero_copy': 'False',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    nv12_codec_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_codec'),
                'launch',
                'hobot_codec_decode.launch.py',
            )
        ),
        launch_arguments={
            'codec_in_mode': 'ros',
            'codec_out_mode': 'shared_mem',
            'codec_sub_topic': '/image',
            'codec_pub_topic': '/hbmem_img',
        }.items(),
    )

    mono2d_body_det_node = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        output='screen',
        parameters=[
            {'model_file_name': LaunchConfiguration('kps_model_file_name')},
            {'model_type': 0},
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
        usb_device_arg,
        start_camera_arg,
        image_width_arg,
        image_height_arg,
        model_arg,
        detection_topic_arg,
        shared_mem_node,
        usb_cam_node,
        nv12_codec_node,
        mono2d_body_det_node,
        follower_node,
    ])
