#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
LOG_DIR="${LOG_DIR:-$ROBOT_WS/log/originbot_mapping}"
PID_FILE="$LOG_DIR/pids.env"

stop_pid() {
  local pid="$1"
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
  fi
}

if [ -f "$PID_FILE" ]; then
  while IFS='=' read -r name pid; do
    case "$name" in
      slam_pid) stop_pid "$pid" ;;
      script_pid) : ;;
    esac
  done < "$PID_FILE"
  rm -f "$PID_FILE"
fi

pkill -f 'ros2 launch originbot_navigation vp100_slam.launch.py' 2>/dev/null || true
pkill -f '/root/robot_ws/install/vp100_ros2/lib/vp100_ros2/vp100_ros2_node' 2>/dev/null || true
pkill -f '/root/robot_ws/install/tarkbot_robot/lib/tarkbot_robot/tarkbot_robot' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/cartographer_ros/cartographer_node' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/cartographer_ros/cartographer_occupancy_grid_node' 2>/dev/null || true

echo "originbot mapping processes stopped"
