from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/image',
        description='Raw image topic to decode',
    )
    output_topic_arg = DeclareLaunchArgument(
        'output_topic',
        default_value='/sign',
        description='Decoded QR payload output topic',
    )
    publish_duplicates_arg = DeclareLaunchArgument(
        'publish_duplicates',
        default_value='false',
        description='Publish repeated identical QR payloads',
    )

    node = Node(
        package='qr_decoder',
        executable='qr_decoder',
        name='qr_decoder',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'output_topic': LaunchConfiguration('output_topic'),
            'publish_duplicates': LaunchConfiguration('publish_duplicates'),
        }],
    )

    return LaunchDescription([
        image_topic_arg,
        output_topic_arg,
        publish_duplicates_arg,
        node,
    ])
