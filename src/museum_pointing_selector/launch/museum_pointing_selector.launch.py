import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parse_triplet(raw_value: str, argument_name: str) -> list[str]:
    parts = str(raw_value).split()
    if len(parts) != 3:
        raise RuntimeError(
            f"Launch argument '{argument_name}' must contain exactly three space-separated values; "
            f"got {raw_value!r}"
        )
    return parts


def _build_static_tf_node(
    context,
    *,
    xyz_argument: str,
    ypr_argument: str,
    parent_frame: str,
    child_frame: str,
    node_name: str,
):
    xyz = _parse_triplet(
        LaunchConfiguration(xyz_argument).perform(context),
        xyz_argument,
    )
    yaw_deg, pitch_deg, roll_deg = (
        float(value)
        for value in _parse_triplet(
            LaunchConfiguration(ypr_argument).perform(context),
            ypr_argument,
        )
    )
    child_frame_value = LaunchConfiguration(child_frame).perform(context) if child_frame == 'camera_frame' else child_frame
    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=node_name,
            arguments=[
                '--x', xyz[0],
                '--y', xyz[1],
                '--z', xyz[2],
                '--yaw', str(math.radians(yaw_deg)),
                '--pitch', str(math.radians(pitch_deg)),
                '--roll', str(math.radians(roll_deg)),
                '--frame-id', parent_frame,
                '--child-frame-id', child_frame_value,
            ],
        )
    ]


def _build_base_footprint_to_base_link_tf_node(context):
    return _build_static_tf_node(
        context,
        xyz_argument='base_footprint_to_base_link_xyz',
        ypr_argument='base_footprint_to_base_link_ypr',
        parent_frame='base_footprint',
        child_frame='base_link',
        node_name='museum_pointing_static_bf_to_bl',
    )


def _build_base_link_to_camera_link_tf_node(context):
    return _build_static_tf_node(
        context,
        xyz_argument='base_link_to_camera_link_xyz',
        ypr_argument='base_link_to_camera_link_ypr',
        parent_frame='base_link',
        child_frame='camera_link',
        node_name='museum_pointing_static_bl_to_cl',
    )


def _build_camera_link_to_camera_frame_tf_node(context):
    camera_frame_value = LaunchConfiguration('camera_frame').perform(context).strip()
    if not camera_frame_value or camera_frame_value == 'camera_link':
        return []
    return _build_static_tf_node(
        context,
        xyz_argument='camera_link_to_camera_frame_xyz',
        ypr_argument='camera_link_to_camera_frame_ypr',
        parent_frame='camera_link',
        child_frame='camera_frame',
        node_name='museum_pointing_static_cl_to_cf',
    )


def generate_launch_description():
    package_share = get_package_share_directory('museum_pointing_selector')
    default_config = os.path.join(
        package_share, 'config', 'museum_pointing_selector.yaml')
    default_semantic_map = os.path.join(
        package_share, 'config', 'semantic_map_museum_map_v5.yaml')

    # Master disable switch (plan guardrail).
    enable_pointing_arg = DeclareLaunchArgument(
        'enable_pointing',
        default_value='true',
        description=(
            'Master enable for the pointing selector. When false, the '
            'node is launched in disabled mode and must NOT forward '
            'anything to /sign.'
        ),
    )

    # ---- TF prerequisite guard (plan task-9) -------------------------------
    # The default is ``false`` so the existing navigation flow is NOT
    # perturbed. Operators opt in by setting ``enable_camera_frame_tf:=true``
    # when they bring up the museum-pointing demo. The two static
    # transforms added under this guard narrowly close the
    # ``base_footprint -> base_link -> camera_link`` gap that the
    # pointing selector needs on top of the existing
    # ``map -> odom -> base_footprint -> laser_link`` chain published
    # by ``vp100_nav.launch.py``.
    enable_camera_frame_tf_arg = DeclareLaunchArgument(
        'enable_camera_frame_tf',
        default_value='false',
        description=(
            'When true, the launch adds the narrowly scoped static '
            'transforms that close the map -> camera_link gap '
            '(base_footprint -> base_link identity, plus a '
            'configurable base_link -> camera_link offset matching '
            'the physical stereo mount). Default false so the '
            'existing navigation flow is not perturbed.'
        ),
    )

    base_footprint_to_base_link_xyz_arg = DeclareLaunchArgument(
        'base_footprint_to_base_link_xyz',
        default_value='0 0 0',
        description=(
            'XYZ translation for the static '
            'base_footprint -> base_link transform. Identity by '
            'default; tune only if the robot description uses a '
            'non-identity convention.'
        ),
    )
    base_footprint_to_base_link_ypr_arg = DeclareLaunchArgument(
        'base_footprint_to_base_link_ypr',
        default_value='0 0 0',
        description=(
            'Yaw pitch roll for the static '
            'base_footprint -> base_link transform (degrees). '
            'Identity by default.'
        ),
    )
    base_link_to_camera_link_xyz_arg = DeclareLaunchArgument(
        'base_link_to_camera_link_xyz',
        default_value='0 0 0.20',
        description=(
            'XYZ translation for the static '
            'base_link -> camera_link transform. Default 0 0 0.20 '
            '(20 cm above the base_link, on the optical axis). '
            'Override to match the actual physical stereo mount.'
        ),
    )
    base_link_to_camera_link_ypr_arg = DeclareLaunchArgument(
        'base_link_to_camera_link_ypr',
        default_value='0 0 0',
        description=(
            'Yaw pitch roll for the static '
            'base_link -> camera_link transform (degrees). '
            'Identity by default; tune to match the actual '
            'physical stereo mount orientation.'
        ),
    )
    camera_link_to_camera_frame_xyz_arg = DeclareLaunchArgument(
        'camera_link_to_camera_frame_xyz',
        default_value='0 0 0',
        description=(
            'XYZ translation for the optional static '
            'camera_link -> camera_frame transform. Default 0 0 0 '
            'because camera_optical_frame should share the same '
            'origin as camera_link.'
        ),
    )
    camera_link_to_camera_frame_ypr_arg = DeclareLaunchArgument(
        'camera_link_to_camera_frame_ypr',
        default_value='-90 0 -90',
        description=(
            'Yaw pitch roll for the optional static '
            'camera_link -> camera_frame transform (degrees). The '
            'default matches the standard ROS optical-frame rotation '
            'used when camera_frame=camera_optical_frame.'
        ),
    )

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to museum_pointing_selector parameter file.',
    )

    semantic_map_arg = DeclareLaunchArgument(
        'semantic_map_file',
        default_value=default_semantic_map,
        description=(
            'Path to the operator-authored exhibit semantic map file '
            '(exhibit ID -> pose/region in map frame).'
        ),
    )

    camera_frame_arg = DeclareLaunchArgument(
        'camera_frame',
        default_value='camera_optical_frame',
        description='Camera optical frame used for stereo + pointing ray.',
    )

    stereo_depth_arg = DeclareLaunchArgument(
        'stereo_depth_topic',
        default_value='/StereoNetNode/stereonet_depth',
        description='StereoNetNode depth image topic.',
    )

    stereo_pointcloud_arg = DeclareLaunchArgument(
        'stereo_pointcloud_topic',
        default_value='/StereoNetNode/stereonet_pointcloud2',
        description='StereoNetNode point cloud topic.',
    )

    stereo_left_image_arg = DeclareLaunchArgument(
        'stereo_left_image_topic',
        default_value='/StereoNetNode/rectify_left_image',
        description='StereoNetNode rectified left image topic.',
    )

    stereo_camera_info_arg = DeclareLaunchArgument(
        'stereo_camera_info_topic',
        default_value='/StereoNetNode/rectify_left_image/camera_info',
        description='StereoNetNode camera info topic paired with the rectified left image.',
    )

    stereo_depth_search_radius_arg = DeclareLaunchArgument(
        'stereo_depth_search_radius',
        default_value='1',
        description='Pixel search radius for nearby valid stereo depth samples.',
    )

    stereo_depth_min_m_arg = DeclareLaunchArgument(
        'stereo_depth_min_m',
        default_value='0.05',
        description='Minimum valid stereo depth in meters.',
    )

    stereo_depth_max_m_arg = DeclareLaunchArgument(
        'stereo_depth_max_m',
        default_value='8.0',
        description='Maximum valid stereo depth in meters.',
    )

    stereo_depth_sample_min_valid_arg = DeclareLaunchArgument(
        'stereo_depth_sample_min_valid',
        default_value='2',
        description='Minimum number of valid depth pixels required inside the sampling patch.',
    )

    stereo_depth_sample_max_spread_m_arg = DeclareLaunchArgument(
        'stereo_depth_sample_max_spread_m',
        default_value='0.12',
        description='Maximum allowed depth spread inside the sampling patch before the sample is rejected.',
    )

    perception_arg = DeclareLaunchArgument(
        'perception_topic',
        default_value='/hobot_hand_lmk_detection',
        description=(
            'Reuse-first hand landmark detection topic (TROS '
            'hand_lmk_detection chain).'
        ),
    )

    debug_topic_arg = DeclareLaunchArgument(
        'debug_topic',
        default_value='/museum_pointing/debug',
        description=(
            'Intermediate debug topic that always carries the latest '
            'pointing candidate, including no-result and TF/geometry '
            'failure states.'
        ),
    )

    debug_marker_topic_arg = DeclareLaunchArgument(
        'debug_marker_topic',
        default_value='/museum_pointing/debug_markers',
        description=(
            'RViz marker topic that shows the currently detected pointing '
            'direction as a live arrow in map frame.'
        ),
    )

    selection_topic_arg = DeclareLaunchArgument(
        'selection_topic',
        default_value='/museum_pointing/selection',
        description='Structured per-frame pointing selection topic consumed by guide/UI layers.',
    )

    selection_top_k_arg = DeclareLaunchArgument(
        'selection_top_k',
        default_value='3',
        description='Maximum number of ranked exhibit candidates to keep in the structured selection payload.',
    )

    selection_min_margin_arg = DeclareLaunchArgument(
        'selection_min_margin',
        default_value='0.08',
        description='Minimum top1-top2 score margin required to avoid the AMBIGUOUS selection state.',
    )

    selection_min_confidence_arg = DeclareLaunchArgument(
        'selection_min_confidence',
        default_value='0.55',
        description='Minimum per-frame selection confidence exposed on the structured selection topic.',
    )

    enable_debug_image_arg = DeclareLaunchArgument(
        'enable_debug_image',
        default_value='false',
        description=(
            'When true, launch a websocket-friendly overlay image node '
            'that renders /museum_pointing/debug on top of the StereoNet '
            'visual image.'
        ),
    )

    debug_image_input_topic_arg = DeclareLaunchArgument(
        'debug_image_input_topic',
        default_value='/StereoNetNode/stereonet_visual',
        description='Raw image topic used as the pointing debug overlay background.',
    )

    debug_image_output_topic_arg = DeclareLaunchArgument(
        'debug_image_output_topic',
        default_value='/museum_pointing/debug_image',
        description='Raw image topic published by the pointing debug overlay node.',
    )

    debug_image_jpeg_output_topic_arg = DeclareLaunchArgument(
        'debug_image_jpeg_output_topic',
        default_value='/museum_pointing/debug_image_jpeg',
        description='JPEG image topic published directly by the pointing debug overlay node.',
    )

    debug_image_publish_jpeg_arg = DeclareLaunchArgument(
        'debug_image_publish_jpeg',
        default_value='true',
        description='When true, publish direct JPEG debug output and bypass external codec.',
    )

    debug_image_publish_raw_arg = DeclareLaunchArgument(
        'debug_image_publish_raw',
        default_value='false',
        description='When true, also publish the raw debug overlay image topic for diagnostics.',
    )

    debug_image_jpeg_quality_arg = DeclareLaunchArgument(
        'debug_image_jpeg_quality',
        default_value='60',
        description='JPEG quality for direct debug image publishing.',
    )

    debug_image_jpeg_scale_arg = DeclareLaunchArgument(
        'debug_image_jpeg_scale',
        default_value='1.0',
        description=(
            'Scale factor for direct JPEG debug output. Keep 1.0 when websocket_smart_topic '
            'overlays detector boxes because those coordinates use the original image size.'
        ),
    )

    debug_image_max_output_fps_arg = DeclareLaunchArgument(
        'debug_image_max_output_fps',
        default_value='10.0',
        description='Maximum raw debug overlay image publish FPS. Use 0 for unlimited.',
    )

    enable_web_status_bridge_arg = DeclareLaunchArgument(
        'enable_web_status_bridge',
        default_value='false',
        description=(
            'When true, write /museum_pointing/debug JSON into the TROS web root '
            'for browser-side pointing overlay rendering.'
        ),
    )

    web_status_output_path_arg = DeclareLaunchArgument(
        'web_status_output_path',
        default_value=(
            '/opt/tros/humble/lib/websocket/webservice/html/TogetheROS/'
            'pointing_status.json'
        ),
        description='Static JSON file polled by the TROS browser pointing overlay.',
    )

    enable_web_smart_throttle_arg = DeclareLaunchArgument(
        'enable_web_smart_throttle',
        default_value='false',
        description=(
            'When true, republish the browser smart overlay topic with latest-only '
            'coalescing and a bounded output FPS before it reaches websocket.'
        ),
    )

    web_smart_input_topic_arg = DeclareLaunchArgument(
        'web_smart_input_topic',
        default_value='/hobot_mono2d_body_detection',
        description='Upstream smart topic consumed by the browser-only websocket throttle relay.',
    )

    web_smart_output_topic_arg = DeclareLaunchArgument(
        'web_smart_output_topic',
        default_value='/museum_pointing/web_smart',
        description='Throttled smart topic for the browser websocket overlay.',
    )

    web_smart_max_output_fps_arg = DeclareLaunchArgument(
        'web_smart_max_output_fps',
        default_value='8.0',
        description='Maximum smart-message publish FPS for the browser websocket relay. Use 0 for unlimited.',
    )

    web_smart_throttle_package_arg = DeclareLaunchArgument(
        'web_smart_throttle_package',
        default_value='museum_pointing_web_throttle',
        description='Package that provides the browser smart throttle executable.',
    )

    web_smart_throttle_executable_arg = DeclareLaunchArgument(
        'web_smart_throttle_executable',
        default_value='web_smart_throttle',
        description='Executable name for the browser smart throttle implementation.',
    )

    sign_topic_arg = DeclareLaunchArgument(
        'sign_topic',
        default_value='/sign',
        description=(
            'Downstream exhibit-selection contract consumed by '
            'museum_guide/museum_ui. Only stable confirmed hits are '
            'forwarded here.'
        ),
    )

    # ---- TF prerequisite static_transform_publishers ----------------------
    static_tf_bf_to_bl = OpaqueFunction(
        function=_build_base_footprint_to_base_link_tf_node,
        condition=IfCondition(LaunchConfiguration('enable_camera_frame_tf')),
    )
    static_tf_bl_to_cl = OpaqueFunction(
        function=_build_base_link_to_camera_link_tf_node,
        condition=IfCondition(LaunchConfiguration('enable_camera_frame_tf')),
    )
    static_tf_cl_to_cf = OpaqueFunction(
        function=_build_camera_link_to_camera_frame_tf_node,
        condition=IfCondition(LaunchConfiguration('enable_camera_frame_tf')),
    )

    node = Node(
        package='museum_pointing_selector',
        executable='museum_pointing_selector',
        name='museum_pointing_selector',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'enable_pointing': LaunchConfiguration('enable_pointing'),
                'semantic_map_file': LaunchConfiguration('semantic_map_file'),
                'camera_frame': LaunchConfiguration('camera_frame'),
                'enable_camera_frame_tf': LaunchConfiguration('enable_camera_frame_tf'),
                'base_footprint_to_base_link_xyz': LaunchConfiguration('base_footprint_to_base_link_xyz'),
                'base_footprint_to_base_link_ypr': LaunchConfiguration('base_footprint_to_base_link_ypr'),
                'base_link_to_camera_link_xyz': LaunchConfiguration('base_link_to_camera_link_xyz'),
                'base_link_to_camera_link_ypr': LaunchConfiguration('base_link_to_camera_link_ypr'),
                'stereo_depth_topic': LaunchConfiguration('stereo_depth_topic'),
                'stereo_pointcloud_topic': LaunchConfiguration('stereo_pointcloud_topic'),
                'stereo_left_image_topic': LaunchConfiguration('stereo_left_image_topic'),
                'stereo_camera_info_topic': LaunchConfiguration('stereo_camera_info_topic'),
                'stereo_depth_search_radius': LaunchConfiguration('stereo_depth_search_radius'),
                'stereo_depth_min_m': LaunchConfiguration('stereo_depth_min_m'),
                'stereo_depth_max_m': LaunchConfiguration('stereo_depth_max_m'),
                'stereo_depth_sample_min_valid': LaunchConfiguration('stereo_depth_sample_min_valid'),
                'stereo_depth_sample_max_spread_m': LaunchConfiguration('stereo_depth_sample_max_spread_m'),
                'perception_topic': LaunchConfiguration('perception_topic'),
                'debug_topic': LaunchConfiguration('debug_topic'),
                'debug_marker_topic': LaunchConfiguration('debug_marker_topic'),
                'selection_topic': LaunchConfiguration('selection_topic'),
                'selection_top_k': LaunchConfiguration('selection_top_k'),
                'selection_min_margin': LaunchConfiguration('selection_min_margin'),
                'selection_min_confidence': LaunchConfiguration('selection_min_confidence'),
                'sign_topic': LaunchConfiguration('sign_topic'),
            },
        ],
    )

    debug_image_node = Node(
        package='museum_pointing_selector',
        executable='pointing_debug_image',
        name='pointing_debug_image',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_debug_image')),
        parameters=[
            {
                'image_topic': LaunchConfiguration('debug_image_input_topic'),
                'debug_topic': LaunchConfiguration('debug_topic'),
                'output_topic': LaunchConfiguration('debug_image_output_topic'),
                'jpeg_output_topic': LaunchConfiguration('debug_image_jpeg_output_topic'),
                'publish_raw': LaunchConfiguration('debug_image_publish_raw'),
                'publish_jpeg': LaunchConfiguration('debug_image_publish_jpeg'),
                'jpeg_quality': LaunchConfiguration('debug_image_jpeg_quality'),
                'jpeg_scale': LaunchConfiguration('debug_image_jpeg_scale'),
                'max_output_fps': LaunchConfiguration('debug_image_max_output_fps'),
            },
        ],
    )

    web_status_bridge_node = Node(
        package='museum_pointing_selector',
        executable='pointing_status_file_bridge',
        name='pointing_status_file_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_web_status_bridge')),
        parameters=[
            {
                'debug_topic': LaunchConfiguration('debug_topic'),
                'output_path': LaunchConfiguration('web_status_output_path'),
            },
        ],
    )

    web_smart_throttle_node = Node(
        package=LaunchConfiguration('web_smart_throttle_package'),
        executable=LaunchConfiguration('web_smart_throttle_executable'),
        name='web_smart_throttle',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_web_smart_throttle')),
        parameters=[
            {
                'input_topic': LaunchConfiguration('web_smart_input_topic'),
                'output_topic': LaunchConfiguration('web_smart_output_topic'),
                'max_output_fps': LaunchConfiguration('web_smart_max_output_fps'),
            },
        ],
    )

    return LaunchDescription([
        enable_pointing_arg,
        enable_camera_frame_tf_arg,
        base_footprint_to_base_link_xyz_arg,
        base_footprint_to_base_link_ypr_arg,
        base_link_to_camera_link_xyz_arg,
        base_link_to_camera_link_ypr_arg,
        camera_link_to_camera_frame_xyz_arg,
        camera_link_to_camera_frame_ypr_arg,
        config_arg,
        semantic_map_arg,
        camera_frame_arg,
        stereo_depth_arg,
        stereo_pointcloud_arg,
        stereo_left_image_arg,
        stereo_camera_info_arg,
        stereo_depth_search_radius_arg,
        stereo_depth_min_m_arg,
        stereo_depth_max_m_arg,
        stereo_depth_sample_min_valid_arg,
        stereo_depth_sample_max_spread_m_arg,
        perception_arg,
        debug_topic_arg,
        debug_marker_topic_arg,
        selection_topic_arg,
        selection_top_k_arg,
        selection_min_margin_arg,
        selection_min_confidence_arg,
        enable_debug_image_arg,
        debug_image_input_topic_arg,
        debug_image_output_topic_arg,
        debug_image_jpeg_output_topic_arg,
        debug_image_publish_raw_arg,
        debug_image_publish_jpeg_arg,
        debug_image_jpeg_quality_arg,
        debug_image_jpeg_scale_arg,
        debug_image_max_output_fps_arg,
        enable_web_status_bridge_arg,
        web_status_output_path_arg,
        enable_web_smart_throttle_arg,
        web_smart_input_topic_arg,
        web_smart_output_topic_arg,
        web_smart_max_output_fps_arg,
        web_smart_throttle_package_arg,
        web_smart_throttle_executable_arg,
        sign_topic_arg,
        static_tf_bf_to_bl,
        static_tf_bl_to_cl,
        static_tf_cl_to_cf,
        node,
        debug_image_node,
        web_status_bridge_node,
        web_smart_throttle_node,
    ])
