#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
DEFAULT_LOG_DIR="$ROBOT_WS/log/originbot_navigation"
FALLBACK_LOG_DIR="${FALLBACK_LOG_DIR:-/tmp/originbot_navigation}"

stop_pid() {
  local pid="$1"
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
  elif command -v sudo >/dev/null 2>&1; then
    sudo -n kill "$pid" 2>/dev/null || true
  fi
}

stop_pid_file() {
  local pid_file="$1"
  [ -f "$pid_file" ] || return 0

  while IFS='=' read -r name pid; do
    case "$name" in
      nav_pid) stop_pid "$pid" ;;
      script_pid) : ;;
    esac
  done < "$pid_file"
  rm -f "$pid_file" 2>/dev/null || sudo -n rm -f "$pid_file" 2>/dev/null || true
}

stop_pid_file "${LOG_DIR:-$DEFAULT_LOG_DIR}/pids.env"
stop_pid_file "$FALLBACK_LOG_DIR/pids.env"

pkill_any() {
  local pattern="$1"
  pkill -f "$pattern" 2>/dev/null || sudo -n pkill -f "$pattern" 2>/dev/null || true
}

pkill_any 'ros2 launch originbot_navigation vp100_nav.launch.py'
pkill_any '/root/robot_ws/install/amcl_global_localizer/lib/amcl_global_localizer/amcl_global_localizer'
pkill_any '__node:=base_footprint_to_laser_link'
pkill_any '/opt/ros/humble/lib/rviz2/rviz2'
pkill_any '__node:=nav2_container'
pkill_any '/opt/ros/humble/lib/rclcpp_components/component_container_isolated'
pkill_any '/opt/ros/humble/lib/nav2_amcl/amcl'
pkill_any '/opt/ros/humble/lib/nav2_controller/controller_server'
pkill_any '/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor'
pkill_any '/opt/ros/humble/lib/nav2_planner/planner_server'
pkill_any '/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator'
pkill_any '/opt/ros/humble/lib/nav2_behaviors/behavior_server'
pkill_any '/opt/ros/humble/lib/nav2_map_server/map_server'
pkill_any '/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager'
pkill_any '/root/robot_ws/install/vp100_ros2/lib/vp100_ros2/vp100_ros2_node'
pkill_any '/root/robot_ws/install/tarkbot_robot/lib/tarkbot_robot/tarkbot_robot'

echo "originbot navigation processes stopped"
