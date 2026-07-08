"""Top-level launch file that brings up the full museum pointing pipeline.

This launch is a thin composition layer on top of the per-package
``museum_pointing_selector.launch.py``. It optionally brings up two
external TROS bringups behind a single ``ros2 launch`` command:

  * ``hobot_stereonet`` via
    ``stereonet_model_web_visual_v2.4_int16.launch.py`` (gated by
    ``start_stereo``). Stereo is the heavier bringup and is OFF by
    default.
  * ``hand_lmk_detection`` from TROS Humble
    (gated by ``start_detector``). The v1 reuse-first assumption is
    that an already-running detector is providing
    ``/hobot_hand_lmk_detection``; the optional bringup is OFF by
    default to avoid double-spawning the detector pipeline.

All operator-facing selector args declared by the per-package launch are
forwarded verbatim into the inner launch via
``IncludeLaunchDescription(launch_arguments=...)`` so the operator can tune
them from this single entrypoint.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


# Defaults match the bringups that ``stereo/run_stereo.sh`` and the
# TROS Humble hand landmark detector use, so the operator can override
# them later without editing this file.
DEFAULT_STEREO_LAUNCH_FILE = (
    '/opt/tros/humble/share/hobot_stereonet/launch/'
    'stereonet_model_web_visual_v2.4_int16.launch.py'
)
DEFAULT_DETECTOR_LAUNCH_FILE = (
    '/opt/tros/humble/share/hand_lmk_detection/launch/'
    'hand_lmk_detection.launch.py'
)


def generate_launch_description():
    package_share = get_package_share_directory('museum_pointing_selector')

    # --- New top-level gating args (4) ---------------------------------

    start_stereo_arg = DeclareLaunchArgument(
        'start_stereo',
        default_value='false',
        description=(
            'When true, also bring up the hobot_stereonet v2.4_int16 '
            'pipeline via the launch file pointed to by '
            'stereo_launch_file. Stereo is the heavier bringup, so the '
            'default is false and the v1 selector assumes stereo topics '
            'are already being published by an out-of-band process.'
        ),
    )

    start_detector_arg = DeclareLaunchArgument(
        'start_detector',
        default_value='false',
        description=(
            'When true, also bring up the TROS hand_lmk_detection '
            'pipeline via the launch file pointed to by '
            'detector_launch_file. The v1 reuse-first default is to '
            'assume an already-running detector is publishing on '
            '/hobot_hand_lmk_detection; the default is false to avoid '
            'double-spawning the detector.'
        ),
    )

    stereo_launch_file_arg = DeclareLaunchArgument(
        'stereo_launch_file',
        default_value=DEFAULT_STEREO_LAUNCH_FILE,
        description=(
            'Absolute path to the stereonet bringup launch file to '
            'include when start_stereo is true. Defaults to the same '
            'file that stereo/run_stereo.sh invokes.'
        ),
    )

    detector_launch_file_arg = DeclareLaunchArgument(
        'detector_launch_file',
        default_value=DEFAULT_DETECTOR_LAUNCH_FILE,
        description=(
            'Absolute path to the TROS hand_lmk_detection bringup '
            'launch file to include when start_detector is true.'
        ),
    )

    # The defaults match museum_pointing_selector.launch.py exactly so
    # that omitting the outer arg produces identical behavior to
    # launching the inner launch directly.

    enable_pointing_arg = DeclareLaunchArgument(
        'enable_pointing',
        default_value='true',
        description=(
            'Master enable for the pointing selector. Forwarded '
            'verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    enable_camera_frame_tf_arg = DeclareLaunchArgument(
        'enable_camera_frame_tf',
        default_value='false',
        description=(
            'When true, forward the selector static TF guard that wires '
            'base_footprint -> base_link -> camera_link. Forwarded '
            'verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    base_footprint_to_base_link_xyz_arg = DeclareLaunchArgument(
        'base_footprint_to_base_link_xyz',
        default_value='0 0 0',
        description=(
            'XYZ translation for the forwarded static '
            'base_footprint -> base_link transform.'
        ),
    )

    base_footprint_to_base_link_ypr_arg = DeclareLaunchArgument(
        'base_footprint_to_base_link_ypr',
        default_value='0 0 0',
        description=(
            'Yaw pitch roll for the forwarded static '
            'base_footprint -> base_link transform (degrees).'
        ),
    )

    base_link_to_camera_link_xyz_arg = DeclareLaunchArgument(
        'base_link_to_camera_link_xyz',
        default_value='0 0 0.20',
        description=(
            'XYZ translation for the forwarded static '
            'base_link -> camera_link transform.'
        ),
    )

    base_link_to_camera_link_ypr_arg = DeclareLaunchArgument(
        'base_link_to_camera_link_ypr',
        default_value='0 0 0',
        description=(
            'Yaw pitch roll for the forwarded static '
            'base_link -> camera_link transform (degrees).'
        ),
    )

    camera_link_to_camera_frame_xyz_arg = DeclareLaunchArgument(
        'camera_link_to_camera_frame_xyz',
        default_value='0 0 0',
        description=(
            'XYZ translation for the optional forwarded static '
            'camera_link -> camera_frame transform.'
        ),
    )

    camera_link_to_camera_frame_ypr_arg = DeclareLaunchArgument(
        'camera_link_to_camera_frame_ypr',
        default_value='-90 0 -90',
        description=(
            'Yaw pitch roll for the optional forwarded static '
            'camera_link -> camera_frame transform (degrees).'
        ),
    )

    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(
            package_share, 'config', 'museum_pointing_selector.yaml'),
        description=(
            'Path to museum_pointing_selector parameter file. Forwarded '
            'verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    semantic_map_file_arg = DeclareLaunchArgument(
        'semantic_map_file',
        default_value=os.path.join(
            package_share, 'config', 'semantic_map_museum_map_v5.yaml'),
        description=(
            'Path to the operator-authored exhibit semantic map file. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    camera_frame_arg = DeclareLaunchArgument(
        'camera_frame',
        default_value='camera_optical_frame',
        description=(
            'Camera optical frame used for stereo + pointing ray. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    stereo_depth_topic_arg = DeclareLaunchArgument(
        'stereo_depth_topic',
        default_value='/StereoNetNode/stereonet_depth',
        description=(
            'StereoNetNode depth image topic. Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    stereo_pointcloud_topic_arg = DeclareLaunchArgument(
        'stereo_pointcloud_topic',
        default_value='/StereoNetNode/stereonet_pointcloud2',
        description=(
            'StereoNetNode point cloud topic. Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    stereo_left_image_topic_arg = DeclareLaunchArgument(
        'stereo_left_image_topic',
        default_value='/StereoNetNode/rectify_left_image',
        description=(
            'StereoNetNode rectified left image topic. Forwarded '
            'verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    stereo_camera_info_topic_arg = DeclareLaunchArgument(
        'stereo_camera_info_topic',
        default_value='/StereoNetNode/rectify_left_image/camera_info',
        description=(
            'StereoNetNode camera info topic paired with the rectified '
            'left image. Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    stereo_depth_search_radius_arg = DeclareLaunchArgument(
        'stereo_depth_search_radius',
        default_value='1',
        description=(
            'Pixel search radius for nearby valid stereo depth samples. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    stereo_depth_min_m_arg = DeclareLaunchArgument(
        'stereo_depth_min_m',
        default_value='0.05',
        description=(
            'Minimum valid stereo depth in meters. Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    stereo_depth_max_m_arg = DeclareLaunchArgument(
        'stereo_depth_max_m',
        default_value='8.0',
        description=(
            'Maximum valid stereo depth in meters. Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    stereo_depth_sample_min_valid_arg = DeclareLaunchArgument(
        'stereo_depth_sample_min_valid',
        default_value='2',
        description=(
            'Minimum number of valid depth pixels required inside the sampling patch. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    stereo_depth_sample_max_spread_m_arg = DeclareLaunchArgument(
        'stereo_depth_sample_max_spread_m',
        default_value='0.12',
        description=(
            'Maximum allowed depth spread inside the sampling patch. Forwarded verbatim '
            'to museum_pointing_selector.launch.py.'
        ),
    )

    perception_topic_arg = DeclareLaunchArgument(
        'perception_topic',
        default_value='/hobot_hand_lmk_detection',
        description=(
            'Reuse-first hand landmark detection topic (TROS '
            'hand_lmk_detection chain). Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    debug_topic_arg = DeclareLaunchArgument(
        'debug_topic',
        default_value='/museum_pointing/debug',
        description=(
            'Intermediate debug topic. Forwarded verbatim to '
            'museum_pointing_selector.launch.py.'
        ),
    )

    debug_marker_topic_arg = DeclareLaunchArgument(
        'debug_marker_topic',
        default_value='/museum_pointing/debug_markers',
        description=(
            'RViz marker topic for the live detected pointing arrow. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    selection_topic_arg = DeclareLaunchArgument(
        'selection_topic',
        default_value='/museum_pointing/selection',
        description=(
            'Structured per-frame pointing selection topic. Forwarded verbatim '
            'to museum_pointing_selector.launch.py.'
        ),
    )

    selection_top_k_arg = DeclareLaunchArgument(
        'selection_top_k',
        default_value='3',
        description=(
            'Maximum number of ranked exhibit candidates to keep in the structured selection '
            'payload. Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    selection_min_margin_arg = DeclareLaunchArgument(
        'selection_min_margin',
        default_value='0.08',
        description=(
            'Minimum top1-top2 score margin required to avoid AMBIGUOUS state. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    selection_min_confidence_arg = DeclareLaunchArgument(
        'selection_min_confidence',
        default_value='0.55',
        description=(
            'Minimum per-frame selection confidence exported on the structured selection topic. '
            'Forwarded verbatim to museum_pointing_selector.launch.py.'
        ),
    )

    enable_debug_image_arg = DeclareLaunchArgument(
        'enable_debug_image',
        default_value='false',
        description=(
            'When true, also launch the browser-friendly pointing debug '
            'image overlay node from museum_pointing_selector.launch.py.'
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
            'Downstream exhibit-selection contract. Forwarded verbatim '
            'to museum_pointing_selector.launch.py.'
        ),
    )

    # --- Composed actions ---------------------------------------------

    per_package_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                package_share,
                'launch',
                'museum_pointing_selector.launch.py',
            )
        ),
        launch_arguments={
            'enable_pointing': LaunchConfiguration('enable_pointing'),
            'enable_camera_frame_tf': LaunchConfiguration('enable_camera_frame_tf'),
            'base_footprint_to_base_link_xyz': LaunchConfiguration(
                'base_footprint_to_base_link_xyz'),
            'base_footprint_to_base_link_ypr': LaunchConfiguration(
                'base_footprint_to_base_link_ypr'),
            'base_link_to_camera_link_xyz': LaunchConfiguration(
                'base_link_to_camera_link_xyz'),
            'base_link_to_camera_link_ypr': LaunchConfiguration(
                'base_link_to_camera_link_ypr'),
            'camera_link_to_camera_frame_xyz': LaunchConfiguration(
                'camera_link_to_camera_frame_xyz'),
            'camera_link_to_camera_frame_ypr': LaunchConfiguration(
                'camera_link_to_camera_frame_ypr'),
            'config_file': LaunchConfiguration('config_file'),
            'semantic_map_file': LaunchConfiguration('semantic_map_file'),
            'camera_frame': LaunchConfiguration('camera_frame'),
            'stereo_depth_topic': LaunchConfiguration('stereo_depth_topic'),
            'stereo_pointcloud_topic': LaunchConfiguration(
                'stereo_pointcloud_topic'),
            'stereo_left_image_topic': LaunchConfiguration(
                'stereo_left_image_topic'),
            'stereo_camera_info_topic': LaunchConfiguration(
                'stereo_camera_info_topic'),
            'stereo_depth_search_radius': LaunchConfiguration(
                'stereo_depth_search_radius'),
            'stereo_depth_min_m': LaunchConfiguration(
                'stereo_depth_min_m'),
            'stereo_depth_max_m': LaunchConfiguration(
                'stereo_depth_max_m'),
            'stereo_depth_sample_min_valid': LaunchConfiguration('stereo_depth_sample_min_valid'),
            'stereo_depth_sample_max_spread_m': LaunchConfiguration('stereo_depth_sample_max_spread_m'),
            'perception_topic': LaunchConfiguration('perception_topic'),
            'debug_topic': LaunchConfiguration('debug_topic'),
            'debug_marker_topic': LaunchConfiguration('debug_marker_topic'),
            'selection_topic': LaunchConfiguration('selection_topic'),
            'selection_top_k': LaunchConfiguration('selection_top_k'),
            'selection_min_margin': LaunchConfiguration('selection_min_margin'),
            'selection_min_confidence': LaunchConfiguration('selection_min_confidence'),
            'enable_debug_image': LaunchConfiguration('enable_debug_image'),
            'debug_image_input_topic': LaunchConfiguration('debug_image_input_topic'),
            'debug_image_output_topic': LaunchConfiguration('debug_image_output_topic'),
            'debug_image_jpeg_output_topic': LaunchConfiguration('debug_image_jpeg_output_topic'),
            'debug_image_publish_raw': LaunchConfiguration('debug_image_publish_raw'),
            'debug_image_publish_jpeg': LaunchConfiguration('debug_image_publish_jpeg'),
            'debug_image_jpeg_quality': LaunchConfiguration('debug_image_jpeg_quality'),
            'debug_image_jpeg_scale': LaunchConfiguration('debug_image_jpeg_scale'),
            'debug_image_max_output_fps': LaunchConfiguration('debug_image_max_output_fps'),
            'enable_web_status_bridge': LaunchConfiguration('enable_web_status_bridge'),
            'web_status_output_path': LaunchConfiguration('web_status_output_path'),
            'enable_web_smart_throttle': LaunchConfiguration('enable_web_smart_throttle'),
            'web_smart_input_topic': LaunchConfiguration('web_smart_input_topic'),
            'web_smart_output_topic': LaunchConfiguration('web_smart_output_topic'),
            'web_smart_max_output_fps': LaunchConfiguration('web_smart_max_output_fps'),
            'web_smart_throttle_package': LaunchConfiguration('web_smart_throttle_package'),
            'web_smart_throttle_executable': LaunchConfiguration('web_smart_throttle_executable'),
            'sign_topic': LaunchConfiguration('sign_topic'),
        }.items(),
    )

    stereo_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            LaunchConfiguration('stereo_launch_file')),
        condition=IfCondition(LaunchConfiguration('start_stereo')),
    )

    detector_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            LaunchConfiguration('detector_launch_file')),
        condition=IfCondition(LaunchConfiguration('start_detector')),
    )

    return LaunchDescription([
        # New gating args
        start_stereo_arg,
        start_detector_arg,
        stereo_launch_file_arg,
        detector_launch_file_arg,
        # Forwarded per-package args
        enable_pointing_arg,
        enable_camera_frame_tf_arg,
        base_footprint_to_base_link_xyz_arg,
        base_footprint_to_base_link_ypr_arg,
        base_link_to_camera_link_xyz_arg,
        base_link_to_camera_link_ypr_arg,
        camera_link_to_camera_frame_xyz_arg,
        camera_link_to_camera_frame_ypr_arg,
        config_file_arg,
        semantic_map_file_arg,
        camera_frame_arg,
        stereo_depth_topic_arg,
        stereo_pointcloud_topic_arg,
        stereo_left_image_topic_arg,
        stereo_camera_info_topic_arg,
        stereo_depth_search_radius_arg,
        stereo_depth_min_m_arg,
        stereo_depth_max_m_arg,
        stereo_depth_sample_min_valid_arg,
        stereo_depth_sample_max_spread_m_arg,
        perception_topic_arg,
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
        # Composed actions
        per_package_launch,
        stereo_bringup,
        detector_bringup,
    ])
