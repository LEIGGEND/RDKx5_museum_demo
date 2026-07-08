#!/usr/bin/env bash
set -euo pipefail

SESSION_NAME="${SESSION_NAME:-museum_demo}"
MUSEUM_DEMO_FORCE_CLEANUP="${MUSEUM_DEMO_FORCE_CLEANUP:-1}"
MUSEUM_UI_TAKEOVER="${MUSEUM_UI_TAKEOVER:-1}"
MUSEUM_UI_URL="${MUSEUM_UI_URL:-http://localhost:8765}"
MUSEUM_UI_PIDFILE="/tmp/museum-ui.pid"
MUSEUM_KIOSK_PIDFILE="/tmp/museum-kiosk.pid"
MUSEUM_UI_OWNERFILE="/tmp/museum-ui.tmux-owner.pid"
MUSEUM_KIOSK_OWNERFILE="/tmp/museum-kiosk.tmux-owner.pid"

stop_owned_pidfile() {
  local pidfile="$1"
  local ownerfile="$2"
  local fallback_pattern="$3"
  [ -f "$pidfile" ] || return 0
  [ -f "$ownerfile" ] || return 0

  local pid
  local owner_pid
  pid="$(cat "$pidfile" 2>/dev/null || true)"
  owner_pid="$(cat "$ownerfile" 2>/dev/null || true)"
  if [ "$pid" != "$owner_pid" ]; then
    rm -f "$ownerfile"
    return 0
  fi
  if [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
    sleep 0.5
    if kill -0 "$pid" 2>/dev/null; then
      kill -9 "$pid" 2>/dev/null || true
    fi
    pkill -f "$fallback_pattern" 2>/dev/null || true
  fi
  rm -f "$pidfile" "$ownerfile"
}

stop_demo_pattern() {
  local pattern="$1"
  pkill -TERM -f "$pattern" 2>/dev/null || true
}

force_stop_demo_pattern() {
  local pattern="$1"
  pkill -KILL -f "$pattern" 2>/dev/null || true
}

cleanup_demo_processes() {
  /root/robot_ws/scripts/stop_originbot_navigation.sh >/dev/null 2>&1 || true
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
  /root/robot_ws/scripts/stop_originbot_navigation.sh >/dev/null 2>&1 || true
  rm -f "$MUSEUM_UI_PIDFILE" "$MUSEUM_KIOSK_PIDFILE" "$MUSEUM_UI_OWNERFILE" "$MUSEUM_KIOSK_OWNERFILE"
}

if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
  tmux kill-session -t "$SESSION_NAME"
  echo "stopped tmux session: $SESSION_NAME"
else
  echo "tmux session not found: $SESSION_NAME"
fi

stop_owned_pidfile "$MUSEUM_KIOSK_PIDFILE" "$MUSEUM_KIOSK_OWNERFILE" "chromium.*$MUSEUM_UI_URL"
stop_owned_pidfile "$MUSEUM_UI_PIDFILE" "$MUSEUM_UI_OWNERFILE" "ros2 run museum_ui museum_ui"

if [ "$MUSEUM_DEMO_FORCE_CLEANUP" = "1" ]; then
  cleanup_demo_processes
fi
