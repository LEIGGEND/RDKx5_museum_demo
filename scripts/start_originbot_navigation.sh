#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
DEFAULT_LOG_DIR="$ROBOT_WS/log/originbot_navigation"
FALLBACK_LOG_DIR="${FALLBACK_LOG_DIR:-/tmp/originbot_navigation}"

MAP_PATH="${MAP_PATH:-$ROBOT_WS/src/originbot_navigation/maps/museum_map_v5.yaml}"
NAV_PARAMS_FILE="${NAV_PARAMS_FILE:-$ROBOT_WS/src/originbot_navigation/param/originbot_nav2.yaml}"
COLLISION_MONITOR_PARAMS_FILE="${COLLISION_MONITOR_PARAMS_FILE:-$ROBOT_WS/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml}"
RVIZ_CONFIG_FILE="${RVIZ_CONFIG_FILE:-$ROBOT_WS/src/originbot_navigation/config/vp100_slam.rviz}"

START_RVIZ="${START_RVIZ:-1}"
START_ROBOT="${START_ROBOT:-1}"
START_LIDAR="${START_LIDAR:-1}"
ENABLE_COLLISION_MONITOR="${ENABLE_COLLISION_MONITOR:-0}"

DISPLAY_VALUE="${DISPLAY_VALUE:-:0}"
XAUTHORITY_VALUE="${XAUTHORITY_VALUE:-/home/sunrise/.Xauthority}"
WLAN_DEVICE="${WLAN_DEVICE:-wlan0}"

resolve_log_dir() {
  local requested_dir="${LOG_DIR:-$DEFAULT_LOG_DIR}"

  mkdir -p "$requested_dir" 2>/dev/null || true
  if [ -d "$requested_dir" ] && [ -w "$requested_dir" ]; then
    printf '%s' "$requested_dir"
    return
  fi

  mkdir -p "$FALLBACK_LOG_DIR"
  printf '%s' "$FALLBACK_LOG_DIR"
}

LOG_DIR="$(resolve_log_dir)"
NAV_LOG="$LOG_DIR/navigation.log"
PID_FILE="$LOG_DIR/pids.env"

if [ ! -f "$MAP_PATH" ]; then
  echo "map yaml not found: $MAP_PATH"
  echo "create or copy a saved map before starting navigation"
  exit 1
fi

if [ ! -f "$NAV_PARAMS_FILE" ]; then
  echo "nav2 params file not found: $NAV_PARAMS_FILE"
  exit 1
fi

if [ "$ENABLE_COLLISION_MONITOR" = "1" ] && [ ! -f "$COLLISION_MONITOR_PARAMS_FILE" ]; then
  echo "collision monitor params file not found: $COLLISION_MONITOR_PARAMS_FILE"
  exit 1
fi

if [ -f "$PID_FILE" ]; then
  while IFS='=' read -r name pid; do
    [ -n "${pid:-}" ] || continue
    if kill -0 "$pid" 2>/dev/null; then
      echo "originbot navigation already appears to be running: $name pid=$pid"
      echo "stop it first: $ROBOT_WS/scripts/stop_originbot_navigation.sh"
      exit 1
    fi
  done < "$PID_FILE"
  if ! rm -f "$PID_FILE"; then
    echo "stale pid file is not removable: $PID_FILE"
    echo "stop it first or remove it manually, then retry"
    exit 1
  fi
fi

if pgrep -f 'ros2 launch originbot_navigation vp100_nav.launch.py' >/dev/null 2>&1; then
  echo "originbot navigation launch is already running"
  echo "stop it first: $ROBOT_WS/scripts/stop_originbot_navigation.sh"
  exit 1
fi

if pgrep -f 'ros2 launch originbot_navigation vp100_slam.launch.py' >/dev/null 2>&1; then
  echo "originbot mapping launch is still running"
  echo "stop it first: $ROBOT_WS/scripts/stop_originbot_mapping.sh"
  exit 1
fi

if [ "$START_RVIZ" = "1" ] && [ ! -f "$XAUTHORITY_VALUE" ]; then
  echo "missing XAUTHORITY file: $XAUTHORITY_VALUE"
  exit 1
fi

touch "$PID_FILE"

source_robot_env() {
  set +u
  source "$ROBOT_WS/envs.sh"
  set -u
}

bool_arg() {
  if [ "$1" = "1" ]; then
    printf 'true'
  else
    printf 'false'
  fi
}

stabilize_wifi() {
  if ! command -v iw >/dev/null 2>&1; then
    return
  fi

  if ! iw dev "$WLAN_DEVICE" info >/dev/null 2>&1; then
    return
  fi

  iw dev "$WLAN_DEVICE" set power_save off >/dev/null 2>&1 || true
  echo "wifi power_save disabled on $WLAN_DEVICE for this session"
  iw dev "$WLAN_DEVICE" link || true
}

nav_start_robot="$(bool_arg "$START_ROBOT")"
nav_start_lidar="$(bool_arg "$START_LIDAR")"
nav_start_rviz="$(bool_arg "$START_RVIZ")"
nav_enable_collision_monitor="$(bool_arg "$ENABLE_COLLISION_MONITOR")"

launch_command="cd $ROBOT_WS && source envs.sh && export DISPLAY=$DISPLAY_VALUE && export XAUTHORITY=$XAUTHORITY_VALUE && exec ros2 launch originbot_navigation vp100_nav.launch.py start_robot:=$nav_start_robot start_lidar:=$nav_start_lidar start_rviz:=$nav_start_rviz enable_collision_monitor:=$nav_enable_collision_monitor map:=$MAP_PATH params_file:=$NAV_PARAMS_FILE collision_monitor_params_file:=$COLLISION_MONITOR_PARAMS_FILE rviz_config_file:=$RVIZ_CONFIG_FILE"

echo "starting navigation stack, log: $NAV_LOG"
nohup bash -lc "$launch_command" >"$NAV_LOG" 2>&1 &
NAV_PID=$!
printf 'script_pid=%s\n' "$$" > "$PID_FILE"
printf 'nav_pid=%s\n' "$NAV_PID" >> "$PID_FILE"

sleep 5
if ! kill -0 "$NAV_PID" 2>/dev/null; then
  echo "navigation stack exited early; check $NAV_LOG"
  rm -f "$PID_FILE"
  exit 1
fi

cd "$ROBOT_WS"
source_robot_env
stabilize_wifi

echo "originbot navigation is running"
echo "map: $MAP_PATH"
echo "collision monitor: $nav_enable_collision_monitor"
echo "rviz display: $DISPLAY_VALUE"
echo "next: wait for /scan to appear in RViz, use 2D Pose Estimate near the robot's real pose, wait for AMCL to settle, then use 2D Goal Pose"
echo "stop: $ROBOT_WS/scripts/stop_originbot_navigation.sh"
echo "log: $NAV_LOG"
