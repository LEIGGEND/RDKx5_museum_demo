#!/usr/bin/env bash
set -euo pipefail

target_home="${TOUCH_PANEL_DESKTOP_HOME:-$HOME}"
target_user=""

if [ "$(id -u)" = "0" ] && [ -d "/home/sunrise" ] && [ -z "${TOUCH_PANEL_DESKTOP_HOME:-}" ]; then
  target_home="/home/sunrise"
  target_user="sunrise"
fi

desktop_dir="${target_home}/.local/share/applications"
autostart_dir="${target_home}/.config/autostart"
launcher_src="/root/robot_ws/src/robot_touch_panel/desktop/robot_touch_panel.desktop"
launcher_dst="${desktop_dir}/robot_touch_panel.desktop"
autostart_dst="${autostart_dir}/robot_touch_panel.desktop"

mkdir -p "$desktop_dir"
mkdir -p "$autostart_dir"
cp "$launcher_src" "$launcher_dst"
cp "$launcher_src" "$autostart_dst"
chmod +x "$launcher_dst"
chmod +x "$autostart_dst"

if [ -n "$target_user" ]; then
  chown -R "$target_user:$target_user" "${target_home}/.local" "${target_home}/.config"
fi

echo "Installed desktop launcher: $launcher_dst"
echo "Installed XFCE autostart launcher: $autostart_dst"
