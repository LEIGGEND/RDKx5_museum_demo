#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
SESSION_NAME="${SESSION_NAME:-museum_demo}"
START_TTS="${START_TTS:-1}"
START_ASR="${START_ASR:-1}"
START_GUIDE="${START_GUIDE:-1}"
START_NAV_BASE="${START_NAV_BASE:-1}"
START_NAV_MANAGER="${START_NAV_MANAGER:-1}"
MUSEUM_NAV_START_RVIZ="${MUSEUM_NAV_START_RVIZ:-0}"
MUSEUM_NAV_ENABLE_COLLISION_MONITOR="${MUSEUM_NAV_ENABLE_COLLISION_MONITOR:-1}"
MUSEUM_NAV_COLLISION_MONITOR_PARAMS_FILE="${MUSEUM_NAV_COLLISION_MONITOR_PARAMS_FILE:-}"
MUSEUM_POINTING="${MUSEUM_POINTING:-0}"
MUSEUM_POINTING_START_CAMERA="${MUSEUM_POINTING_START_CAMERA:-0}"
MUSEUM_POINTING_START_STEREO="${MUSEUM_POINTING_START_STEREO:-0}"
MUSEUM_POINTING_START_DETECTOR="${MUSEUM_POINTING_START_DETECTOR:-0}"
MUSEUM_POINTING_START_JPEG_ENCODER="${MUSEUM_POINTING_START_JPEG_ENCODER:-0}"
MUSEUM_POINTING_START_JPEG_DECODER="${MUSEUM_POINTING_START_JPEG_DECODER:-0}"
MUSEUM_POINTING_START_WEBSOCKET="${MUSEUM_POINTING_START_WEBSOCKET:-0}"
MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF="${MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF:-1}"
MUSEUM_POINTING_ENABLE_DEBUG_IMAGE="${MUSEUM_POINTING_ENABLE_DEBUG_IMAGE:-0}"
MUSEUM_POINTING_ENABLE_WEB_STATUS_BRIDGE="${MUSEUM_POINTING_ENABLE_WEB_STATUS_BRIDGE:-1}"
MUSEUM_POINTING_ENABLE_WEB_SMART_THROTTLE="${MUSEUM_POINTING_ENABLE_WEB_SMART_THROTTLE:-1}"
MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_XYZ="${MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_XYZ:-0 0 0}"
MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_YPR="${MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_YPR:-0 0 0}"
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ="${MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ:-0.132 0 0.30}"
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR="${MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR:-0 -30 0}"
MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_XYZ="${MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_XYZ:-0 0 0}"
MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_YPR="${MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_YPR:--90 0 -90}"
MUSEUM_POINTING_CAMERA_FRAME="${MUSEUM_POINTING_CAMERA_FRAME:-camera_optical_frame}"
MUSEUM_POINTING_CONFIG_FILE="${MUSEUM_POINTING_CONFIG_FILE:-$ROBOT_WS/src/museum_pointing_selector/config/museum_pointing_selector.yaml}"
MUSEUM_POINTING_SEMANTIC_MAP_FILE="${MUSEUM_POINTING_SEMANTIC_MAP_FILE:-$ROBOT_WS/src/museum_pointing_selector/config/semantic_map_museum_map_v5.yaml}"
MUSEUM_POINTING_PERCEPTION_TOPIC="${MUSEUM_POINTING_PERCEPTION_TOPIC:-/hobot_hand_lmk_detection}"
MUSEUM_POINTING_WEB_SMART_INPUT_TOPIC="${MUSEUM_POINTING_WEB_SMART_INPUT_TOPIC:-/hobot_mono2d_body_detection}"
MUSEUM_POINTING_WEB_SMART_OUTPUT_TOPIC="${MUSEUM_POINTING_WEB_SMART_OUTPUT_TOPIC:-/museum_pointing/web_smart}"
MUSEUM_POINTING_WEB_SMART_MAX_OUTPUT_FPS="${MUSEUM_POINTING_WEB_SMART_MAX_OUTPUT_FPS:-8.0}"
MUSEUM_POINTING_MONO2D_MODEL_FILE="${MUSEUM_POINTING_MONO2D_MODEL_FILE:-/opt/tros/humble/lib/mono2d_body_detection/config/multitask_body_head_face_hand_kps_960x544.hbm}"
MUSEUM_POINTING_HAND_LMK_MODEL_FILE="${MUSEUM_POINTING_HAND_LMK_MODEL_FILE:-/opt/tros/humble/lib/hand_lmk_detection/config/handLMKs.hbm}"
MUSEUM_POINTING_WEBSOCKET_IMAGE_TOPIC="${MUSEUM_POINTING_WEBSOCKET_IMAGE_TOPIC:-/mono2d_input_jpeg}"
MUSEUM_POINTING_WEBSOCKET_IMAGE_TYPE="${MUSEUM_POINTING_WEBSOCKET_IMAGE_TYPE:-mjpeg}"
MUSEUM_POINTING_WEBSOCKET_SMART_TOPIC="${MUSEUM_POINTING_WEBSOCKET_SMART_TOPIC:-/museum_pointing/web_smart}"
MUSEUM_POINTING_WEBSOCKET_OUTPUT_FPS="${MUSEUM_POINTING_WEBSOCKET_OUTPUT_FPS:-8}"
MUSEUM_POINTING_WEBSOCKET_ONLY_SHOW_IMAGE="${MUSEUM_POINTING_WEBSOCKET_ONLY_SHOW_IMAGE:-False}"
MUSEUM_POINTING_CODEC_CHANNEL="${MUSEUM_POINTING_CODEC_CHANNEL:-0}"
MUSEUM_POINTING_CODEC_INPUT_TOPIC="${MUSEUM_POINTING_CODEC_INPUT_TOPIC:-/StereoNetNode/rectify_left_image}"
MUSEUM_POINTING_CODEC_OUTPUT_TOPIC="${MUSEUM_POINTING_CODEC_OUTPUT_TOPIC:-/mono2d_input_jpeg}"
MUSEUM_POINTING_CODEC_INPUT_FORMAT="${MUSEUM_POINTING_CODEC_INPUT_FORMAT:-nv12}"
MUSEUM_POINTING_CODEC_JPG_QUALITY="${MUSEUM_POINTING_CODEC_JPG_QUALITY:-60.0}"
MUSEUM_POINTING_CODEC_INPUT_FPS="${MUSEUM_POINTING_CODEC_INPUT_FPS:-15}"
MUSEUM_POINTING_CODEC_OUTPUT_FPS="${MUSEUM_POINTING_CODEC_OUTPUT_FPS:-8}"
MUSEUM_POINTING_CODEC_DECODE_CHANNEL="${MUSEUM_POINTING_CODEC_DECODE_CHANNEL:-2}"
MUSEUM_POINTING_CODEC_DECODE_INPUT_TOPIC="${MUSEUM_POINTING_CODEC_DECODE_INPUT_TOPIC:-/mono2d_input_jpeg}"
MUSEUM_POINTING_CODEC_DECODE_OUTPUT_TOPIC="${MUSEUM_POINTING_CODEC_DECODE_OUTPUT_TOPIC:-/mono2d_input_nv12_image}"
MUSEUM_POINTING_CODEC_DECODE_OUTPUT_FPS="${MUSEUM_POINTING_CODEC_DECODE_OUTPUT_FPS:-6}"
MUSEUM_POINTING_STEREO_RENDER_PERF="${MUSEUM_POINTING_STEREO_RENDER_PERF:-False}"
MUSEUM_POINTING_STEREO_PUBLISH_PCD_ENABLED="${MUSEUM_POINTING_STEREO_PUBLISH_PCD_ENABLED:-False}"
MUSEUM_POINTING_STEREO_PUBLISH_ORIGIN_ENABLE="${MUSEUM_POINTING_STEREO_PUBLISH_ORIGIN_ENABLE:-False}"
MUSEUM_POINTING_STEREO_PUBLISH_VISUAL_ENABLED="${MUSEUM_POINTING_STEREO_PUBLISH_VISUAL_ENABLED:-False}"
MUSEUM_POINTING_STEREO_PUB_WEB="${MUSEUM_POINTING_STEREO_PUB_WEB:-False}"
START_MUSEUM_UI="${START_MUSEUM_UI:-0}"
START_MUSEUM_KIOSK="${START_MUSEUM_KIOSK:-0}"
START_MUSEUM_UI_STATE="${START_MUSEUM_UI_STATE:-0}"
MUSEUM_DEMO_TAKEOVER="${MUSEUM_DEMO_TAKEOVER:-1}"
MUSEUM_UI_TAKEOVER="${MUSEUM_UI_TAKEOVER:-1}"
MUSEUM_UI_URL="${MUSEUM_UI_URL:-http://localhost:8765}"
NAV_MANAGER_NODE_NAME="${NAV_MANAGER_NODE_NAME:-museum_navigation_manager_tmux}"
MUSEUM_UI_PIDFILE="/tmp/museum-ui.pid"
MUSEUM_KIOSK_PIDFILE="/tmp/museum-kiosk.pid"
MUSEUM_UI_OWNERFILE="/tmp/museum-ui.tmux-owner.pid"
MUSEUM_KIOSK_OWNERFILE="/tmp/museum-kiosk.tmux-owner.pid"

if ! command -v tmux >/dev/null 2>&1; then
  echo "tmux is not installed or not in PATH"
  exit 1
fi

if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
  echo "tmux session already exists: $SESSION_NAME"
  echo "attach: tmux attach -t $SESSION_NAME"
  echo "stop: $ROBOT_WS/scripts/stop_museum_demo_tmux.sh"
  exit 1
fi

base_env="cd $ROBOT_WS && source envs.sh && source install/setup.bash"

stop_demo_pattern() {
  local pattern="$1"
  pkill -TERM -f "$pattern" 2>/dev/null || true
}

force_stop_demo_pattern() {
  local pattern="$1"
  pkill -KILL -f "$pattern" 2>/dev/null || true
}

to_ros_bool() {
  local value="${1:-False}"
  case "$value" in
    1|true|TRUE|True|yes|YES|on|ON)
      printf 'True'
      ;;
    0|false|FALSE|False|no|NO|off|OFF)
      printf 'False'
      ;;
    *)
      printf '%s' "$value"
      ;;
  esac
}

cleanup_demo_processes() {
  "$ROBOT_WS/scripts/stop_originbot_navigation.sh" >/dev/null 2>&1 || true
  local patterns=(
    "ros2 run matcha_tts matcha_tts"
    "/matcha_tts/lib/matcha_tts/matcha_tts"
    "ros2 run hobot_tts hobot_tts"
    "/hobot_tts/lib/hobot_tts/hobot_tts"
    "ros2 launch sensevoice_ros2"
    "/sensevoice_ros2/lib/sensevoice_ros2/sensevoice_ros2"
    "ros2 launch museum_guide"
    "/museum_guide/lib/museum_guide/museum_guide"
    "scripts/start_originbot_navigation.sh"
    "ros2 launch originbot_navigation vp100_nav.launch.py"
    "ros2 launch museum_navigation_manager museum_navigation_manager.launch.py"
    "/museum_navigation_manager/lib/museum_navigation_manager/museum_navigation_manager"
    "/museum_navigation_manager/lib/museum_navigation_manager/museum_debug_status"
    "/museum_navigation_manager/lib/museum_navigation_manager/museum_semantic_map_markers"
    "ros2 launch museum_pointing_selector museum_pointing_selector_full.launch.py"
    "ros2 launch museum_pointing_selector museum_pointing_selector.launch.py"
    "/museum_pointing_selector/lib/museum_pointing_selector/museum_pointing_selector"
    "/museum_pointing_selector/lib/museum_pointing_selector/pointing_debug_image"
    "/museum_pointing_selector/lib/museum_pointing_selector/pointing_status_file_bridge"
    "/museum_pointing_selector/lib/museum_pointing_selector/web_smart_throttle"
    "bash stereo/run_cam.sh"
    "ros2 launch mipi_cam mipi_cam_dual_channel.launch.py"
    "/mipi_cam/lib/mipi_cam/mipi_cam"
    "bash stereo/run_stereo.sh"
    "ros2 launch hobot_stereonet"
    "/hobot_stereonet/lib/hobot_stereonet/stereonet_model_node"
    "ros2 run mono2d_body_detection mono2d_body_detection"
    "/mono2d_body_detection/lib/mono2d_body_detection/mono2d_body_detection"
    "ros2 run hand_lmk_detection hand_lmk_detection"
    "/hand_lmk_detection/lib/hand_lmk_detection/hand_lmk_detection"
    "__node:=museum_pointing_static_bf_to_bl"
    "__node:=museum_pointing_static_bl_to_cl"
    "__node:=museum_pointing_static_cl_to_cf"
    "ros2 launch websocket websocket.launch.py"
    "/websocket/lib/websocket/websocket"
    "ros2 launch hobot_codec hobot_codec_encode.launch.py"
    "ros2 launch hobot_codec hobot_codec_decode.launch.py"
    "/hobot_codec/lib/hobot_codec/hobot_codec_republish"
  )
  if [ "$MUSEUM_UI_TAKEOVER" = "1" ]; then
    patterns+=(
      "ros2 run museum_ui museum_ui"
      "/museum_ui/lib/museum_ui/museum_ui"
      "chromium.*$MUSEUM_UI_URL"
    )
  fi
  for pattern in "${patterns[@]}"; do
    stop_demo_pattern "$pattern"
  done
  sleep 1
  for pattern in "${patterns[@]}"; do
    force_stop_demo_pattern "$pattern"
  done
  "$ROBOT_WS/scripts/stop_originbot_navigation.sh" >/dev/null 2>&1 || true
  rm -f "$MUSEUM_UI_PIDFILE" "$MUSEUM_KIOSK_PIDFILE" "$MUSEUM_UI_OWNERFILE" "$MUSEUM_KIOSK_OWNERFILE"
}

if [ "$MUSEUM_DEMO_TAKEOVER" = "1" ]; then
  cleanup_demo_processes
fi

if [ "$MUSEUM_UI_TAKEOVER" = "1" ]; then
  rm -f "$MUSEUM_UI_PIDFILE" "$MUSEUM_KIOSK_PIDFILE" "$MUSEUM_UI_OWNERFILE" "$MUSEUM_KIOSK_OWNERFILE"
fi

if [ "$START_TTS" = "1" ] || [ "$START_ASR" = "1" ]; then
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" preflight
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" apply || true
else
  echo "audio preflight skipped because START_TTS=$START_TTS START_ASR=$START_ASR"
fi

new_window() {
  local window_name="$1"
  local command="$2"
  tmux new-window -t "$SESSION_NAME" -n "$window_name" "bash -lc '$command; exec bash'"
}

tmux new-session -d -s "$SESSION_NAME" -n status "bash -lc 'cd $ROBOT_WS && source envs.sh && source install/setup.bash && echo museum demo tmux session ready && echo attach: tmux attach -t $SESSION_NAME && echo stop: $ROBOT_WS/scripts/stop_museum_demo_tmux.sh && exec bash'"
tmux set-option -t "$SESSION_NAME" mouse on

if [ "$START_TTS" = "1" ]; then
  new_window tts "$base_env && ros2 run matcha_tts matcha_tts --ros-args -p playback_device:=\$PLAYBACK_DEVICE -p speed:=1.12"
fi

if [ "$START_ASR" = "1" ]; then
  new_window asr "$base_env && ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py micphone_name:=\$ASR_DEVICE asr_pub_topic_name:=/asr_text"
fi

if [ "$START_GUIDE" = "1" ]; then
  new_window guide "$base_env && ros2 launch museum_guide museum_guide.launch.py config_file:=$ROBOT_WS/src/museum_guide/config/museum_guide.yaml"
fi

pointing_args="enable_pointing:=true config_file:=$MUSEUM_POINTING_CONFIG_FILE semantic_map_file:=$MUSEUM_POINTING_SEMANTIC_MAP_FILE camera_frame:=$MUSEUM_POINTING_CAMERA_FRAME perception_topic:=$MUSEUM_POINTING_PERCEPTION_TOPIC"
if [ "$MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF" = "1" ]; then
  pointing_args="$pointing_args enable_camera_frame_tf:=true"
  pointing_args="$pointing_args base_footprint_to_base_link_xyz:=\"$MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_XYZ\""
  pointing_args="$pointing_args base_footprint_to_base_link_ypr:=\"$MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_YPR\""
  pointing_args="$pointing_args base_link_to_camera_link_xyz:=\"$MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ\""
  pointing_args="$pointing_args base_link_to_camera_link_ypr:=\"$MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR\""
  pointing_args="$pointing_args camera_link_to_camera_frame_xyz:=\"$MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_XYZ\""
  pointing_args="$pointing_args camera_link_to_camera_frame_ypr:=\"$MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_YPR\""
fi
if [ "$MUSEUM_POINTING_ENABLE_DEBUG_IMAGE" = "1" ]; then
  pointing_args="$pointing_args enable_debug_image:=true"
fi
if [ "$MUSEUM_POINTING_ENABLE_WEB_STATUS_BRIDGE" = "1" ]; then
  pointing_args="$pointing_args enable_web_status_bridge:=true"
fi
if [ "$MUSEUM_POINTING_ENABLE_WEB_SMART_THROTTLE" = "1" ]; then
  pointing_args="$pointing_args enable_web_smart_throttle:=true"
  pointing_args="$pointing_args web_smart_input_topic:=$MUSEUM_POINTING_WEB_SMART_INPUT_TOPIC"
  pointing_args="$pointing_args web_smart_output_topic:=$MUSEUM_POINTING_WEB_SMART_OUTPUT_TOPIC"
  pointing_args="$pointing_args web_smart_max_output_fps:=$MUSEUM_POINTING_WEB_SMART_MAX_OUTPUT_FPS"
fi

if [ "$MUSEUM_POINTING" = "1" ]; then
  if [ "$MUSEUM_POINTING_START_CAMERA" = "1" ]; then
    new_window pointing-cam "$base_env && bash stereo/run_cam.sh"
  fi
  if [ "$MUSEUM_POINTING_START_STEREO" = "1" ]; then
    new_window pointing-stereo "$base_env && bash stereo/run_stereo.sh --use_mipi_cam False --stereonet_pub_web $MUSEUM_POINTING_STEREO_PUB_WEB --publish_pcd_enabled $MUSEUM_POINTING_STEREO_PUBLISH_PCD_ENABLED --publish_origin_enable $MUSEUM_POINTING_STEREO_PUBLISH_ORIGIN_ENABLE --publish_visual_enabled $MUSEUM_POINTING_STEREO_PUBLISH_VISUAL_ENABLED --render_perf $MUSEUM_POINTING_STEREO_RENDER_PERF"
  fi
  if [ "$MUSEUM_POINTING_START_DETECTOR" = "1" ]; then
    if [ "$MUSEUM_POINTING_START_JPEG_DECODER" = "1" ]; then
      new_window pointing-decode "$base_env && ros2 launch hobot_codec hobot_codec_decode.launch.py codec_channel:=$MUSEUM_POINTING_CODEC_DECODE_CHANNEL codec_in_mode:=ros codec_in_format:=jpeg codec_out_mode:=ros codec_out_format:=nv12 codec_sub_topic:=$MUSEUM_POINTING_CODEC_DECODE_INPUT_TOPIC codec_pub_topic:=$MUSEUM_POINTING_CODEC_DECODE_OUTPUT_TOPIC codec_output_framerate:=$MUSEUM_POINTING_CODEC_DECODE_OUTPUT_FPS"
      new_window pointing-mono2d "$base_env && ros2 run mono2d_body_detection mono2d_body_detection --ros-args --log-level warn -p model_file_name:=$MUSEUM_POINTING_MONO2D_MODEL_FILE -p model_type:=0 -p is_shared_mem_sub:=0 -p ros_img_topic_name:=$MUSEUM_POINTING_CODEC_DECODE_OUTPUT_TOPIC -p ai_msg_pub_topic_name:=/hobot_mono2d_body_detection"
    else
      new_window pointing-mono2d "$base_env && ros2 run mono2d_body_detection mono2d_body_detection --ros-args --log-level warn -p model_file_name:=$MUSEUM_POINTING_MONO2D_MODEL_FILE -p model_type:=0 -p is_shared_mem_sub:=0 -p ros_img_topic_name:=/StereoNetNode/rectify_left_image -p ai_msg_pub_topic_name:=/hobot_mono2d_body_detection"
    fi
    new_window pointing-hand "$base_env && ros2 run hand_lmk_detection hand_lmk_detection --ros-args --log-level warn -p model_file_name:=$MUSEUM_POINTING_HAND_LMK_MODEL_FILE -p ai_msg_pub_topic_name:=/hobot_hand_lmk_detection -p ai_msg_sub_topic_name:=/hobot_mono2d_body_detection -p is_shared_mem_sub:=0 -r /image_raw:=/StereoNetNode/rectify_left_image"
  fi
  new_window pointing "$base_env && ros2 launch museum_pointing_selector museum_pointing_selector_full.launch.py $pointing_args"
fi

if [ "$MUSEUM_POINTING" = "1" ] && [ "$MUSEUM_POINTING_START_JPEG_ENCODER" = "1" ]; then
  new_window pointing-jpeg "$base_env && ros2 launch hobot_codec hobot_codec_encode.launch.py codec_channel:=$MUSEUM_POINTING_CODEC_CHANNEL codec_in_mode:=ros codec_in_format:=$MUSEUM_POINTING_CODEC_INPUT_FORMAT codec_out_mode:=ros codec_out_format:=jpeg codec_sub_topic:=$MUSEUM_POINTING_CODEC_INPUT_TOPIC codec_pub_topic:=$MUSEUM_POINTING_CODEC_OUTPUT_TOPIC codec_jpg_quality:=$MUSEUM_POINTING_CODEC_JPG_QUALITY codec_input_framerate:=$MUSEUM_POINTING_CODEC_INPUT_FPS codec_output_framerate:=$MUSEUM_POINTING_CODEC_OUTPUT_FPS"
fi

if [ "$MUSEUM_POINTING" = "1" ] && [ "$MUSEUM_POINTING_START_WEBSOCKET" = "1" ]; then
  websocket_only_show_image="$(to_ros_bool "$MUSEUM_POINTING_WEBSOCKET_ONLY_SHOW_IMAGE")"
  new_window pointing-web "$base_env && ros2 launch websocket websocket.launch.py websocket_image_topic:=$MUSEUM_POINTING_WEBSOCKET_IMAGE_TOPIC websocket_image_type:=$MUSEUM_POINTING_WEBSOCKET_IMAGE_TYPE websocket_only_show_image:=$websocket_only_show_image websocket_smart_topic:=$MUSEUM_POINTING_WEBSOCKET_SMART_TOPIC websocket_output_fps:=$MUSEUM_POINTING_WEBSOCKET_OUTPUT_FPS"
fi

nav_base_command="$base_env && START_RVIZ=$MUSEUM_NAV_START_RVIZ ENABLE_COLLISION_MONITOR=$MUSEUM_NAV_ENABLE_COLLISION_MONITOR"
if [ -n "$MUSEUM_NAV_COLLISION_MONITOR_PARAMS_FILE" ]; then
  nav_base_command="$nav_base_command COLLISION_MONITOR_PARAMS_FILE=\"$MUSEUM_NAV_COLLISION_MONITOR_PARAMS_FILE\""
fi
nav_base_command="$nav_base_command ./scripts/start_originbot_navigation.sh && tail -n +1 -f $ROBOT_WS/log/originbot_navigation/navigation.log"

if [ "$START_NAV_BASE" = "1" ]; then
  new_window nav-base "$nav_base_command"
else
  tmux new-window -t "$SESSION_NAME" -n nav-base "bash -lc 'echo navigation base startup skipped because START_NAV_BASE=$START_NAV_BASE; exec bash'"
fi

if [ "$START_NAV_MANAGER" = "1" ]; then
  new_window nav-manager "$base_env && ros2 launch museum_navigation_manager museum_navigation_manager.launch.py executor_type:=nav2 nav_share_dir:=auto node_name:=$NAV_MANAGER_NODE_NAME"
else
  tmux new-window -t "$SESSION_NAME" -n nav-manager "bash -lc 'echo navigation manager startup skipped because START_NAV_MANAGER=$START_NAV_MANAGER; exec bash'"
fi

if [ "$START_MUSEUM_UI" = "1" ]; then
  new_window ui "$base_env && echo \$\$ > $MUSEUM_UI_PIDFILE && echo \$\$ > $MUSEUM_UI_OWNERFILE && exec ros2 run museum_ui museum_ui"
fi

if [ "$START_MUSEUM_KIOSK" = "1" ]; then
  new_window kiosk "export DISPLAY=\${DISPLAY:-:0} XAUTHORITY=\${XAUTHORITY:-/root/.Xauthority}; if [ -f /var/run/lightdm/root/:0 ]; then xauth -f /var/run/lightdm/root/:0 extract - :0 2>/dev/null | xauth merge - 2>/dev/null || true; fi; echo \$\$ > $MUSEUM_KIOSK_PIDFILE && echo \$\$ > $MUSEUM_KIOSK_OWNERFILE && exec /snap/bin/chromium --no-sandbox --kiosk --no-first-run --disable-infobars --disable-session-crashed-bubble --incognito $MUSEUM_UI_URL"
fi

if [ "$START_MUSEUM_UI_STATE" = "1" ]; then
  new_window ui-state "while true; do clear; date; curl -fsS $MUSEUM_UI_URL/api/state || echo museum_ui HTTP not ready; echo; sleep 1; done"
fi

tmux select-window -t "$SESSION_NAME:status"

echo "tmux museum demo started: $SESSION_NAME"
echo "attach: tmux attach -t $SESSION_NAME"
echo "stop: $ROBOT_WS/scripts/stop_museum_demo_tmux.sh"
echo "museum_voice: START_TTS=$START_TTS START_ASR=$START_ASR START_GUIDE=$START_GUIDE"
echo "museum_nav: START_NAV_BASE=$START_NAV_BASE START_NAV_MANAGER=$START_NAV_MANAGER START_RVIZ=$MUSEUM_NAV_START_RVIZ COLLISION_MONITOR=$MUSEUM_NAV_ENABLE_COLLISION_MONITOR COLLISION_MONITOR_PARAMS_FILE=${MUSEUM_NAV_COLLISION_MONITOR_PARAMS_FILE:-default}"
echo "museum_ui: START_MUSEUM_UI=$START_MUSEUM_UI START_MUSEUM_KIOSK=$START_MUSEUM_KIOSK START_MUSEUM_UI_STATE=$START_MUSEUM_UI_STATE MUSEUM_UI_TAKEOVER=$MUSEUM_UI_TAKEOVER MUSEUM_DEMO_TAKEOVER=$MUSEUM_DEMO_TAKEOVER"
echo "museum_pointing: MUSEUM_POINTING=$MUSEUM_POINTING START_CAMERA=$MUSEUM_POINTING_START_CAMERA START_STEREO=$MUSEUM_POINTING_START_STEREO START_DETECTOR=$MUSEUM_POINTING_START_DETECTOR START_JPEG_ENCODER=$MUSEUM_POINTING_START_JPEG_ENCODER START_JPEG_DECODER=$MUSEUM_POINTING_START_JPEG_DECODER START_WEBSOCKET=$MUSEUM_POINTING_START_WEBSOCKET ENABLE_CAMERA_FRAME_TF=$MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF"
