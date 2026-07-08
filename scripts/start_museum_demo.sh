#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
LOG_DIR="$ROBOT_WS/log/museum_demo"
PID_FILE="$LOG_DIR/pids.env"
START_CAMERA="${START_CAMERA:-1}"
CAMERA_LAUNCH_FILE="${CAMERA_LAUNCH_FILE:-/root/dev_ws/src/originbot_bringup/launch/camera.launch.py}"

# Museum-pointing selector. OFF by default so the legacy
# museum-guide flow is unchanged when the operator does not opt in.
# The two sub-flags are only honored when MUSEUM_POINTING=1.
MUSEUM_POINTING="${MUSEUM_POINTING:-0}"
MUSEUM_POINTING_START_STEREO="${MUSEUM_POINTING_START_STEREO:-0}"
MUSEUM_POINTING_START_DETECTOR="${MUSEUM_POINTING_START_DETECTOR:-0}"
MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF="${MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF:-1}"
MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_XYZ="${MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_XYZ:-0 0 0}"
MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_YPR="${MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_YPR:-0 0 0}"
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ="${MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ:-0 0 0.20}"
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR="${MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR:-0 0 0}"
MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_XYZ="${MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_XYZ:-0 0 0}"
MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_YPR="${MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_YPR:--90 0 -90}"
MUSEUM_POINTING_CAMERA_FRAME="${MUSEUM_POINTING_CAMERA_FRAME:-camera_optical_frame}"

mkdir -p "$LOG_DIR"

if [ -f "$PID_FILE" ]; then
  while IFS='=' read -r name pid; do
    [ -n "${pid:-}" ] || continue
    if kill -0 "$pid" 2>/dev/null; then
      echo "museum demo already appears to be running: $name pid=$pid"
      echo "run: $ROBOT_WS/scripts/stop_museum_demo.sh"
      exit 1
    fi
  done < "$PID_FILE"
  rm -f "$PID_FILE"
fi

touch "$PID_FILE"

start_process() {
  local name="$1"
  local command="$2"
  local log_file="$LOG_DIR/$name.log"
  echo "starting $name, log: $log_file"
  bash -lc "$command" >"$log_file" 2>&1 &
  local pid=$!
  printf '%s=%s\n' "$name" "$pid" >> "$PID_FILE"
  sleep 1
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "$name exited early; check $log_file"
    exit 1
  fi
}

base_env="cd $ROBOT_WS && source envs.sh && source install/setup.bash"

if [ "$START_TTS" = "1" ] || [ "$START_ASR" = "1" ]; then
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" preflight
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" apply || true
else
  echo "audio preflight skipped because START_TTS=$START_TTS START_ASR=$START_ASR"
fi

start_process tts "$base_env && exec ros2 run matcha_tts matcha_tts --ros-args -p playback_device:=\$PLAYBACK_DEVICE -p speed:=1.12"
start_process asr "$base_env && exec ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py micphone_name:=\$ASR_DEVICE asr_pub_topic_name:=/asr_text"

if [ "$START_CAMERA" = "1" ]; then
  start_process camera "source /opt/tros/humble/setup.bash && exec ros2 launch $CAMERA_LAUNCH_FILE"
else
  echo "skipping camera because START_CAMERA=$START_CAMERA"
fi

start_process guide "$base_env && exec ros2 launch museum_guide museum_guide.launch.py config_file:=$ROBOT_WS/src/museum_guide/config/museum_guide.yaml"

if [ "$MUSEUM_POINTING" = "1" ]; then
  pointing_args="enable_pointing:=true camera_frame:=$MUSEUM_POINTING_CAMERA_FRAME"
  if [ "$MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF" = "1" ]; then
    pointing_args="$pointing_args enable_camera_frame_tf:=true"
    pointing_args="$pointing_args base_footprint_to_base_link_xyz:=\"$MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_XYZ\""
    pointing_args="$pointing_args base_footprint_to_base_link_ypr:=\"$MUSEUM_POINTING_BASE_FOOTPRINT_TO_BASE_LINK_YPR\""
    pointing_args="$pointing_args base_link_to_camera_link_xyz:=\"$MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ\""
    pointing_args="$pointing_args base_link_to_camera_link_ypr:=\"$MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR\""
    pointing_args="$pointing_args camera_link_to_camera_frame_xyz:=\"$MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_XYZ\""
    pointing_args="$pointing_args camera_link_to_camera_frame_ypr:=\"$MUSEUM_POINTING_CAMERA_LINK_TO_CAMERA_FRAME_YPR\""
    echo "museum pointing: enabling static camera TF bridge via MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF=1"
  fi
  if [ "$MUSEUM_POINTING_START_STEREO" = "1" ]; then
    pointing_args="$pointing_args start_stereo:=true"
    echo "museum pointing: also bringing up hobot_stereonet via MUSEUM_POINTING_START_STEREO=1"
  fi
  if [ "$MUSEUM_POINTING_START_DETECTOR" = "1" ]; then
    pointing_args="$pointing_args start_detector:=true"
    echo "museum pointing: also bringing up hand_lmk_detection via MUSEUM_POINTING_START_DETECTOR=1"
  fi
  start_process pointing "$base_env && exec ros2 launch museum_pointing_selector museum_pointing_selector_full.launch.py $pointing_args"
  echo "museum pointing is enabled; stop it with: $ROBOT_WS/scripts/stop_museum_pointing.sh"
else
  echo "museum pointing is disabled by default; set MUSEUM_POINTING=1 to enable it"
fi

echo "museum demo started"
echo "logs: $LOG_DIR"
echo "pids: $PID_FILE"
echo "stop: $ROBOT_WS/scripts/stop_museum_demo.sh"
echo "watch guide log: tail -f $LOG_DIR/guide.log"
