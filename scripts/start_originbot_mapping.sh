#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
LOG_DIR="${LOG_DIR:-$ROBOT_WS/log/originbot_mapping}"
SLAM_LOG="$LOG_DIR/slam.log"
PID_FILE="$LOG_DIR/pids.env"

START_RVIZ="${START_RVIZ:-1}"
START_ROBOT="${START_ROBOT:-1}"
START_LIDAR="${START_LIDAR:-1}"

DISPLAY_VALUE="${DISPLAY_VALUE:-:0}"
XAUTHORITY_VALUE="${XAUTHORITY_VALUE:-/home/sunrise/.Xauthority}"

LINEAR_SPEED="${LINEAR_SPEED:-0.15}"
ANGULAR_SPEED="${ANGULAR_SPEED:-0.80}"
SPEED_STEP="${SPEED_STEP:-0.10}"
AUTO_SAVE_MAP="${AUTO_SAVE_MAP:-1}"
MAP_SAVE_DIR="${MAP_SAVE_DIR:-$ROBOT_WS/src/originbot_navigation/maps}"
MAP_NAME="${MAP_NAME:-museum_map}"
MAP_SAVE_TIMEOUT="${MAP_SAVE_TIMEOUT:-10000.0}"
MAP_SETTLE_SECONDS="${MAP_SETTLE_SECONDS:-1.5}"
WLAN_DEVICE="${WLAN_DEVICE:-wlan0}"

mkdir -p "$LOG_DIR"

if [ -f "$PID_FILE" ]; then
  while IFS='=' read -r name pid; do
    [ -n "${pid:-}" ] || continue
    if kill -0 "$pid" 2>/dev/null; then
      echo "originbot mapping already appears to be running: $name pid=$pid"
      echo "stop it first: $ROBOT_WS/scripts/stop_originbot_mapping.sh"
      exit 1
    fi
  done < "$PID_FILE"
  rm -f "$PID_FILE"
fi

if pgrep -f 'ros2 launch originbot_navigation vp100_slam.launch.py' >/dev/null 2>&1; then
  echo "originbot mapping launch is already running"
  echo "stop it first: $ROBOT_WS/scripts/stop_originbot_mapping.sh"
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

cleanup() {
  rm -f "$PID_FILE"
  if [ -n "${SLAM_PID:-}" ] && kill -0 "$SLAM_PID" 2>/dev/null; then
    kill "$SLAM_PID" 2>/dev/null || true
    wait "$SLAM_PID" 2>/dev/null || true
  fi
}

save_map() {
  if [ "$AUTO_SAVE_MAP" != "1" ]; then
    return
  fi

  if [ -z "${SLAM_PID:-}" ] || ! kill -0 "$SLAM_PID" 2>/dev/null; then
    echo "skipping map save because the SLAM stack is no longer running"
    return
  fi

  mkdir -p "$MAP_SAVE_DIR"
  local map_prefix="$MAP_SAVE_DIR/$MAP_NAME"

  echo "waiting ${MAP_SETTLE_SECONDS}s for Cartographer to settle before saving"
  sleep "$MAP_SETTLE_SECONDS"

  echo "saving map to ${map_prefix}.yaml and ${map_prefix}.pgm"
  if ros2 run nav2_map_server map_saver_cli -f "$map_prefix" --ros-args -p save_map_timeout:="$MAP_SAVE_TIMEOUT"; then
    echo "map saved: ${map_prefix}.yaml"
    echo "map saved: ${map_prefix}.pgm"
  else
    echo "map save failed; SLAM log: $SLAM_LOG"
    return 1
  fi
}

trap cleanup EXIT INT TERM

if [ "$START_RVIZ" = "1" ] && [ ! -f "$XAUTHORITY_VALUE" ]; then
  echo "missing XAUTHORITY file: $XAUTHORITY_VALUE"
  exit 1
fi

slam_start_robot="$(bool_arg "$START_ROBOT")"
slam_start_lidar="$(bool_arg "$START_LIDAR")"
slam_start_rviz="$(bool_arg "$START_RVIZ")"

launch_command="cd $ROBOT_WS && source envs.sh && export DISPLAY=$DISPLAY_VALUE && export XAUTHORITY=$XAUTHORITY_VALUE && exec ros2 launch originbot_navigation vp100_slam.launch.py start_robot:=$slam_start_robot start_lidar:=$slam_start_lidar start_rviz:=$slam_start_rviz"

echo "starting SLAM stack, log: $SLAM_LOG"
bash -lc "$launch_command" >"$SLAM_LOG" 2>&1 &
SLAM_PID=$!
printf 'script_pid=%s\n' "$$" > "$PID_FILE"
printf 'slam_pid=%s\n' "$SLAM_PID" >> "$PID_FILE"

sleep 3
if ! kill -0 "$SLAM_PID" 2>/dev/null; then
  echo "SLAM stack exited early; check $SLAM_LOG"
  exit 1
fi

cd "$ROBOT_WS"
source_robot_env
stabilize_wifi

echo "SLAM stack is running"
echo "RViz display: $DISPLAY_VALUE"
echo "teleop keys: w/a/s/d move, u/j speed, space or k stop, q quit"
if [ "$AUTO_SAVE_MAP" = "1" ]; then
  echo "when teleop exits, this script saves the map to $MAP_SAVE_DIR/$MAP_NAME and then stops the SLAM stack"
else
  echo "when teleop exits, this script stops the SLAM stack too"
fi

set +e
python3 "$ROBOT_WS/scripts/wasd_teleop.py" \
  --linear-speed "$LINEAR_SPEED" \
  --angular-speed "$ANGULAR_SPEED" \
  --speed-step "$SPEED_STEP"
teleop_status=$?
set -e

save_map

exit "$teleop_status"
