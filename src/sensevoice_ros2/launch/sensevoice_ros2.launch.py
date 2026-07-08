# Copyright (c) 2024，D-Robotics.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('sensevoice_ros2'),
                'config',
                'sensevoice_vad.yaml'
            ]),
            description='sensevoice_ros2 YAML config file'),
        DeclareLaunchArgument(
            'micphone_name',
            default_value='plughw:0,0',
            description='audio capture id'),
        DeclareLaunchArgument(
            'asr_pub_topic_name',
            default_value='/asr_text',
            description='hobot audio publish topic name'),
        DeclareLaunchArgument(
            'audio_asr_model',
            default_value='sense-voice-small-fp16.gguf',
            description='hobot audio asr model'),
        DeclareLaunchArgument(
            'language',
            default_value='zh',
            description='language type'),
        # 启动音频采集pkg
        Node(
            package='sensevoice_ros2',
            executable='sensevoice_ros2',
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {"micphone_name": LaunchConfiguration('micphone_name')},
                {"asr_model": LaunchConfiguration('audio_asr_model')},
                {"language": LaunchConfiguration('language')},
                {"asr_pub_topic_name": LaunchConfiguration(
                    'asr_pub_topic_name')}
            ],
            arguments=['--ros-args', '--log-level', 'warn']
        )
    ])
