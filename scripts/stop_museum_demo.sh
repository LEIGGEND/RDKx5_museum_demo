#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
LOG_DIR="$ROBOT_WS/log/museum_demo"
PID_FILE="$LOG_DIR/pids.env"

if [ ! -f "$PID_FILE" ]; then
  echo "no museum demo pid file found: $PID_FILE"
  exit 0
fi

while IFS='=' read -r name pid; do
  [ -n "${pid:-}" ] || continue
  if kill -0 "$pid" 2>/dev/null; then
    echo "stopping $name pid=$pid"
    kill "$pid" 2>/dev/null || true
  fi
done < "$PID_FILE"

sleep 3

while IFS='=' read -r name pid; do
  [ -n "${pid:-}" ] || continue
  if kill -0 "$pid" 2>/dev/null; then
    echo "force stopping $name pid=$pid"
    kill -9 "$pid" 2>/dev/null || true
  fi
done < "$PID_FILE"

rm -f "$PID_FILE"
echo "museum demo stopped"
