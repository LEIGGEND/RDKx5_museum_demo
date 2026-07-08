#!/usr/bin/env bash
set -euo pipefail

export DISPLAY="${DISPLAY:-:0}"

resolve_lock_file() {
  if [ -n "${ROBOT_TOUCH_PANEL_LOCK_FILE:-}" ]; then
    printf '%s\n' "$ROBOT_TOUCH_PANEL_LOCK_FILE"
    return 0
  fi
  printf '%s\n' "/tmp/robot_touch_panel.lock"
}

LOCK_FILE="$(resolve_lock_file)"
mkdir -p "$(dirname "$LOCK_FILE")"

exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "robot_touch_panel is already running; skipping duplicate launch"
  exit 0
fi

if [ -z "${XAUTHORITY:-}" ]; then
  if [ -f "/home/sunrise/.Xauthority" ]; then
    export XAUTHORITY="/home/sunrise/.Xauthority"
  elif [ -f "/var/run/lightdm/root/:0" ]; then
    export XAUTHORITY="/var/run/lightdm/root/:0"
  fi
fi

cd /root/robot_ws
set +u
source envs.sh
set -u

if [ "$(id -u)" -eq 0 ]; then
  exec ros2 run robot_touch_panel touch_panel "$@"
else
  exec sudo -n env DISPLAY="$DISPLAY" XAUTHORITY="$XAUTHORITY" \
    ROBOT_TOUCH_PANEL_LOCK_FILE="$LOCK_FILE" \
    bash -lc 'cd /root/robot_ws && source envs.sh && exec ros2 run robot_touch_panel touch_panel "$@"' bash "$@"
fi
