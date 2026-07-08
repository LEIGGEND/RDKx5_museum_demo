#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
DEFAULT_DISPLAY="${ROBOT_DISPLAY_NAME:-:0}"
DEFAULT_CONNECTOR="${ROBOT_DISPLAY_CONNECTOR:-HDMI-1}"
DEFAULT_SESSION_USER="${ROBOT_DISPLAY_SESSION_USER:-sunrise}"
LOCK_FILE="${ROBOT_DISPLAY_LOCK_FILE:-/tmp/robot_display_recover.lock}"
TOUCH_PANEL_START_SCRIPT="${ROBOT_TOUCH_PANEL_START_SCRIPT:-/root/robot_ws/src/robot_touch_panel/scripts/start_touch_panel.sh}"
TOUCH_PANEL_LOG_FILE="${ROBOT_TOUCH_PANEL_LOG_FILE:-/tmp/robot_touch_panel_autorestart.log}"
SYSTEMD_SERVICE_SOURCE="$ROBOT_WS/systemd/robot-hdmi-recover.service"
SYSTEMD_PATH_SOURCE="$ROBOT_WS/systemd/robot-hdmi-recover.path"
SYSTEMD_SERVICE_TARGET="/etc/systemd/system/robot-hdmi-recover.service"
SYSTEMD_PATH_TARGET="/etc/systemd/system/robot-hdmi-recover.path"

usage() {
  cat <<'EOF'
Usage:
  robot_display_ctl.sh status
  robot_display_ctl.sh recover [connector]
  robot_display_ctl.sh recover-hard [connector]
  robot_display_ctl.sh ensure-touch-panel
  robot_display_ctl.sh restart-lightdm
  robot_display_ctl.sh install-service

Environment overrides:
  ROBOT_DISPLAY_NAME=:0
  ROBOT_DISPLAY_CONNECTOR=HDMI-1
  ROBOT_DISPLAY_SESSION_USER=sunrise
  ROBOT_DISPLAY_SETTLE_SECONDS=2

Examples:
  robot_display_ctl.sh status
  robot_display_ctl.sh recover
  ROBOT_DISPLAY_CONNECTOR=HDMI-1 robot_display_ctl.sh recover HDMI-1
  robot_display_ctl.sh install-service
EOF
}

print_connector_statuses() {
  local found=0
  for status_file in /sys/class/drm/*/status; do
    [ -f "$status_file" ] || continue
    found=1
    printf '%s: %s\n' "$status_file" "$(cat "$status_file")"
  done
  if [ "$found" -eq 0 ]; then
    echo "No DRM connector status files found"
  fi
}

connector_status_path() {
  local connector="$1"
  local drm_connector="$connector"
  case "$connector" in
    HDMI-[0-9]*)
      drm_connector="HDMI-A-${connector#HDMI-}"
      ;;
  esac
  local explicit="/sys/class/drm/card0-${drm_connector}/status"
  if [ -f "$explicit" ]; then
    printf '%s\n' "$explicit"
    return 0
  fi
  for status_file in /sys/class/drm/*/status; do
    [ -f "$status_file" ] || continue
    case "$status_file" in
      *"/${drm_connector}/status")
        printf '%s\n' "$status_file"
        return 0
        ;;
      *"card0-${drm_connector}/status")
        printf '%s\n' "$status_file"
        return 0
        ;;
    esac
  done
  return 1
}

find_xauthority() {
  local session_user="$1"
  local session_home="/home/$session_user"
  local candidates=()

  if [ -n "${XAUTHORITY:-}" ] && [ -r "${XAUTHORITY}" ]; then
    candidates+=("$XAUTHORITY")
  fi
  candidates+=(
    "$session_home/.Xauthority"
    "/var/run/lightdm/root/:0"
    "/root/.Xauthority"
  )

  local candidate
  for candidate in "${candidates[@]}"; do
    if [ -r "$candidate" ]; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  return 1
}

run_xrandr() {
  local display_name="$1"
  local xauthority_file="$2"
  shift 2
  DISPLAY="$display_name" XAUTHORITY="$xauthority_file" xrandr "$@"
}

touch_panel_running() {
  pgrep -u "$DEFAULT_SESSION_USER" -f '/robot_touch_panel/.*/touch_panel|ros2 run robot_touch_panel touch_panel' >/dev/null 2>&1
}

wait_for_x_session() {
  local xauthority_file="$1"
  local attempts=0
  while [ "$attempts" -lt 20 ]; do
    if DISPLAY="$DEFAULT_DISPLAY" XAUTHORITY="$xauthority_file" xset q >/dev/null 2>&1; then
      return 0
    fi
    attempts=$((attempts + 1))
    sleep 1
  done
  return 1
}

start_touch_panel() {
  local xauthority_file="$1"
  if touch_panel_running; then
    echo "Touch panel already running"
    return 0
  fi
  if [ ! -x "$TOUCH_PANEL_START_SCRIPT" ]; then
    echo "Touch panel start script not executable: $TOUCH_PANEL_START_SCRIPT" >&2
    return 1
  fi
  echo "Launching touch panel for $DEFAULT_SESSION_USER"
  runuser -u "$DEFAULT_SESSION_USER" -- bash -lc \
    "DISPLAY='$DEFAULT_DISPLAY' XAUTHORITY='$xauthority_file' nohup '$TOUCH_PANEL_START_SCRIPT' >> '$TOUCH_PANEL_LOG_FILE' 2>&1 < /dev/null &"
}

ensure_touch_panel_running() {
  local xauthority_file
  if ! xauthority_file="$(find_xauthority "$DEFAULT_SESSION_USER")"; then
    echo "Unable to find XAUTHORITY for touch panel launch" >&2
    return 1
  fi
  if ! wait_for_x_session "$xauthority_file"; then
    echo "X session did not become ready on $DEFAULT_DISPLAY" >&2
    return 1
  fi
  start_touch_panel "$xauthority_file"
}

show_status() {
  local connector="${1:-$DEFAULT_CONNECTOR}"
  echo "--- display manager ---"
  systemctl is-active lightdm 2>/dev/null || true
  echo "--- drm connectors ---"
  print_connector_statuses
  echo "--- xauthority ---"
  if find_xauthority "$DEFAULT_SESSION_USER" >/tmp/robot_display_xauthority_path 2>/dev/null; then
    cat /tmp/robot_display_xauthority_path
    rm -f /tmp/robot_display_xauthority_path
  else
    echo "No readable XAUTHORITY found"
  fi
  echo "--- xrandr ---"
  local xauthority_file
  if xauthority_file="$(find_xauthority "$DEFAULT_SESSION_USER")"; then
    run_xrandr "$DEFAULT_DISPLAY" "$xauthority_file" --query || true
  else
    echo "Skipping xrandr because no readable XAUTHORITY was found"
  fi
  echo "--- gui processes ---"
  ps -eo pid,user,cmd | grep -E 'robot_touch_panel|chromium.*/localhost:8765|museum-kiosk' | grep -v grep || true
  echo "--- watcher units ---"
  systemctl is-enabled robot-hdmi-recover.path 2>/dev/null || true
  systemctl is-active robot-hdmi-recover.path 2>/dev/null || true
  echo "connector target: $connector"
}

recover_display() {
  local connector="${1:-$DEFAULT_CONNECTOR}"
  local settle_seconds="${ROBOT_DISPLAY_SETTLE_SECONDS:-2}"
  local xauthority_file
  local status_file

  if ! xauthority_file="$(find_xauthority "$DEFAULT_SESSION_USER")"; then
    echo "Unable to find a readable XAUTHORITY for display recovery" >&2
    return 1
  fi
  if ! status_file="$(connector_status_path "$connector")"; then
    echo "Unable to locate DRM status file for connector: $connector" >&2
    return 1
  fi
  if [ "$(cat "$status_file")" != "connected" ]; then
    echo "Connector $connector is not connected; current state: $(cat "$status_file")" >&2
    return 1
  fi

  exec 9>"$LOCK_FILE"
  if ! flock -n 9; then
    echo "Display recovery already running; skipping duplicate request"
    return 0
  fi

  sleep "$settle_seconds"
  echo "Reapplying X11 mode for $connector on $DEFAULT_DISPLAY using $xauthority_file"
  run_xrandr "$DEFAULT_DISPLAY" "$xauthority_file" --output "$connector" --off || true
  sleep 1
  run_xrandr "$DEFAULT_DISPLAY" "$xauthority_file" --output "$connector" --auto --primary
  DISPLAY="$DEFAULT_DISPLAY" XAUTHORITY="$xauthority_file" xset dpms force on || true
  DISPLAY="$DEFAULT_DISPLAY" XAUTHORITY="$xauthority_file" xset s reset || true
  run_xrandr "$DEFAULT_DISPLAY" "$xauthority_file" --query
}

recover_display_hard() {
  local connector="${1:-$DEFAULT_CONNECTOR}"
  recover_display "$connector"
  sleep 1
  restart_lightdm
}

restart_lightdm() {
  echo "Restarting lightdm without rebooting the robot"
  systemctl restart lightdm
  local attempts=0
  while [ "$attempts" -lt 20 ]; do
    if touch_panel_running; then
      echo "Touch panel returned via session startup"
      return 0
    fi
    sleep 1
    attempts=$((attempts + 1))
  done
  ensure_touch_panel_running
}

install_service() {
  if [ ! -f "$SYSTEMD_SERVICE_SOURCE" ] || [ ! -f "$SYSTEMD_PATH_SOURCE" ]; then
    echo "Missing systemd template(s) under $ROBOT_WS/systemd" >&2
    exit 1
  fi
  install -m 644 "$SYSTEMD_SERVICE_SOURCE" "$SYSTEMD_SERVICE_TARGET"
  install -m 644 "$SYSTEMD_PATH_SOURCE" "$SYSTEMD_PATH_TARGET"
  systemctl daemon-reload
  systemctl enable --now robot-hdmi-recover.path
  systemctl status robot-hdmi-recover.path --no-pager
}

main() {
  local command="${1:-status}"
  case "$command" in
    status)
      show_status "${2:-$DEFAULT_CONNECTOR}"
      ;;
    recover)
      recover_display "${2:-$DEFAULT_CONNECTOR}"
      ;;
    recover-hard)
      recover_display_hard "${2:-$DEFAULT_CONNECTOR}"
      ;;
    ensure-touch-panel)
      ensure_touch_panel_running
      ;;
    restart-lightdm)
      restart_lightdm
      ;;
    install-service)
      install_service
      ;;
    *)
      usage
      exit 1
      ;;
  esac
}

main "$@"
