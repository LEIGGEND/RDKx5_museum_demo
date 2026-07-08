#!/usr/bin/env bash
# Companion stop script for the optional museum-pointing selector.
#
# This script only touches the museum-pointing selector and the
# optional stereonet / hand-lmk-detection bringups it may have
# started. It leaves the rest of the museum demo (tts / asr /
# camera / qr / museum_guide / person_follower) running.
#
# The single-instance guard follows the same pattern as
# scripts/stop_originbot_mapping.sh: it only kills processes that
# are tracked under the `pointing` name in the shared pid file and
# uses very specific pkill patterns so an unrelated ros2 launch is
# never clobbered.
#
# Safety properties:
#   * Safe to run when the feature is disabled: the pid file has no
#     `pointing` entry, no ros2 launch matches our patterns, and the
#     script prints a single "not running" line and exits 0.
#   * Safe to run while the rest of the museum demo is up: only the
#     `pointing` line is removed from the shared pid file; the
#     tts/asr/camera/qr/guide/person_follower lines are preserved.
#
# Usage:
#   # Stop only the selector (stereo / detector keep running)
#   /root/robot_ws/scripts/stop_museum_pointing.sh
#
#   # Stop the selector and any optional stereonet / detector that
#   # were started by the same demo
#   MUSEUM_POINTING_START_STEREO=1 \
#   MUSEUM_POINTING_START_DETECTOR=1 \
#     /root/robot_ws/scripts/stop_museum_pointing.sh

set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
LOG_DIR="${LOG_DIR:-$ROBOT_WS/log/museum_demo}"
PID_FILE="$LOG_DIR/pids.env"

# Optional-bringup env vars must match what the operator passed to
# start_museum_demo.sh. They default to 0 so the stop script is
# conservative: it never kills a process it did not help start.
MUSEUM_POINTING_START_STEREO="${MUSEUM_POINTING_START_STEREO:-0}"
MUSEUM_POINTING_START_DETECTOR="${MUSEUM_POINTING_START_DETECTOR:-0}"

stop_pid() {
  local pid="$1"
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
  fi
}

# Filter the shared pid file. Only the `pointing` line is acted on;
# all other entries are preserved verbatim so the rest of the museum
# demo keeps running.
removed_pointing=0
if [ -f "$PID_FILE" ]; then
  tmp_file="$(mktemp "${PID_FILE}.tmp.XXXXXX")"
  while IFS='=' read -r name pid; do
    case "$name" in
      pointing)
        stop_pid "$pid"
        removed_pointing=1
        ;;
      *)
        printf '%s=%s\n' "$name" "$pid" >> "$tmp_file"
        ;;
    esac
  done < "$PID_FILE"
  mv "$tmp_file" "$PID_FILE"
fi

# Catch any ros2 launch subprocess tree that was spawned by the
# pointing selector. Each pkill pattern is intentionally specific
# to a single launch command so we never clobber an unrelated
# process.
pkill -f 'ros2 launch museum_pointing_selector museum_pointing_selector_full.launch.py' 2>/dev/null || true
pkill -f 'ros2 launch museum_pointing_selector museum_pointing_selector.launch.py' 2>/dev/null || true

# Optional bringups. Only kill them if the operator confirms they
# were started by the same demo.
if [ "$MUSEUM_POINTING_START_STEREO" = "1" ]; then
  pkill -f 'ros2 launch hobot_stereonet' 2>/dev/null || true
fi
if [ "$MUSEUM_POINTING_START_DETECTOR" = "1" ]; then
  pkill -f 'ros2 launch hand_lmk_detection' 2>/dev/null || true
fi

if [ "$removed_pointing" = "1" ]; then
  echo "museum pointing stopped"
else
  echo "museum pointing is not running; nothing to stop"
fi
