#!/usr/bin/env bash

export ROBOT_WS="/root/robot_ws"
export TROS_SETUP="/opt/tros/humble/setup.bash"
export ROBOT_WS_SETUP="$ROBOT_WS/install/setup.bash"
export ROBOT_AUDIO_CONFIG="$ROBOT_WS/config/robot_audio.env"

if [ -f "$ROBOT_AUDIO_CONFIG" ]; then
  source "$ROBOT_AUDIO_CONFIG"
fi

export QWEN_MODEL="/root/llm_config/Qwen2.5-0.5B-Instruct-Q4_0.gguf"
export ROBOT_AUDIO_ASR_DEVICE="${ASR_DEVICE:-${ROBOT_AUDIO_ASR_DEVICE:-robot_mic}}"
export ROBOT_AUDIO_PLAYBACK_DEVICE="${PLAYBACK_DEVICE:-${ROBOT_AUDIO_PLAYBACK_DEVICE:-robot_speaker}}"
export ASR_DEVICE="$($ROBOT_WS/scripts/robot_audio_ctl.sh resolve-device asr "$ROBOT_AUDIO_ASR_DEVICE" 2>/dev/null || printf '%s' "$ROBOT_AUDIO_ASR_DEVICE")"
export PLAYBACK_DEVICE="$($ROBOT_WS/scripts/robot_audio_ctl.sh resolve-device playback "$ROBOT_AUDIO_PLAYBACK_DEVICE" 2>/dev/null || printf '%s' "$ROBOT_AUDIO_PLAYBACK_DEVICE")"

if [ ! -f "$TROS_SETUP" ]; then
  echo "[robot_ws] missing TROS setup: $TROS_SETUP" >&2
  return 1 2>/dev/null || exit 1
fi

source "$TROS_SETUP"

if [ -f "$ROBOT_WS_SETUP" ]; then
  source "$ROBOT_WS_SETUP"
else
  echo "[robot_ws] workspace install not found yet: $ROBOT_WS_SETUP" >&2
  echo "[robot_ws] run: cd $ROBOT_WS && colcon build" >&2
fi

alias croot='cd /root/robot_ws'
alias build_robot_ws='cd /root/robot_ws && colcon build'
alias list_robot_pkgs='ros2 pkg prefix hobot_tts && ros2 pkg prefix sensevoice_ros2 && ros2 pkg prefix hobot_llamacpp'

robot_workflow_help() {
  cat <<'EOF'
[robot_ws] Agent workflow quick reference

Start every command session with:
  cd /root/robot_ws
  source envs.sh

Core docs:
  AGENTS.md
  docs/agent_workflow/README.md
  docs/project_memory/
  docs/runbooks/
  docs/superpowers/specs/
  docs/superpowers/plans/

Project-local Agent skills:
  .opencode/skill/load-mem.md
  .opencode/skill/save-mem.md

Recommended loop:
  load memory -> inspect code/runbooks -> write spec/plan -> implement -> verify -> save memory

Useful checks:
  robot_check_env
  colcon build --packages-select <package>
  python3 -m py_compile <changed-python-file>
  ros2 launch <package> <launch-file> --show-args

Museum demo tmux display knobs:
  robot_start_museum_demo_tmux
  MUSEUM_NAV_ENABLE_COLLISION_MONITOR=0 robot_start_museum_demo_tmux
  START_MUSEUM_UI=0 robot_start_museum_demo_tmux
  START_MUSEUM_KIOSK=0 robot_start_museum_demo_tmux
  START_MUSEUM_UI_STATE=0 robot_start_museum_demo_tmux
  MUSEUM_UI_TAKEOVER=0 robot_start_museum_demo_tmux
EOF
}

robot_memory_dir() {
  echo "$ROBOT_WS/docs/project_memory"
}

robot_new_memory_file() {
  local topic="${1:-checkpoint}"
  local safe_topic
  safe_topic="$(printf '%s' "$topic" | tr '[:upper:]' '[:lower:]' | tr -cs 'a-z0-9_-' '-')"
  echo "$ROBOT_WS/docs/project_memory/$(date +%F)-${safe_topic}.md"
}

robot_new_spec_file() {
  local topic="${1:-feature}"
  local safe_topic
  safe_topic="$(printf '%s' "$topic" | tr '[:upper:]' '[:lower:]' | tr -cs 'a-z0-9_-' '-')"
  echo "$ROBOT_WS/docs/superpowers/specs/$(date +%F)-${safe_topic}-design.md"
}

robot_new_plan_file() {
  local topic="${1:-feature}"
  local safe_topic
  safe_topic="$(printf '%s' "$topic" | tr '[:upper:]' '[:lower:]' | tr -cs 'a-z0-9_-' '-')"
  echo "$ROBOT_WS/docs/superpowers/plans/$(date +%F)-${safe_topic}.md"
}

robot_audio_devices() {
  echo "--- capture devices ---"
  arecord -l
  echo "--- playback devices ---"
  aplay -l
}

robot_audio_status() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" status
}

robot_audio_apply() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" apply
}

robot_audio_preflight() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" preflight
}

robot_audio_resolve_asr() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" resolve-device asr "${1:-$ROBOT_AUDIO_ASR_DEVICE}"
}

robot_audio_resolve_playback() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" resolve-device playback "${1:-$ROBOT_AUDIO_PLAYBACK_DEVICE}"
}

robot_audio_output() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" output "$1"
}

robot_audio_input() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" input "$1"
}

robot_audio_playback_device() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" playback-device "$1"
}

robot_audio_asr_device() {
  "$ROBOT_WS/scripts/robot_audio_ctl.sh" asr-device "$1"
}

robot_check_env() {
  echo "ROBOT_WS=$ROBOT_WS"
  echo "install layout: $(cat "$ROBOT_WS/install/.colcon_install_layout" 2>/dev/null || echo missing)"
  echo "QWEN_MODEL=$QWEN_MODEL"
  echo "ROBOT_AUDIO_ASR_DEVICE=$ROBOT_AUDIO_ASR_DEVICE"
  echo "ASR_DEVICE=$ASR_DEVICE"
  echo "ROBOT_AUDIO_PLAYBACK_DEVICE=$ROBOT_AUDIO_PLAYBACK_DEVICE"
  echo "PLAYBACK_DEVICE=$PLAYBACK_DEVICE"
  echo "--- package prefixes ---"
  ros2 pkg prefix hobot_tts 2>/dev/null || true
  ros2 pkg prefix sensevoice_ros2 2>/dev/null || true
  ros2 pkg prefix hobot_llamacpp 2>/dev/null || true
  ros2 pkg prefix audio_msg 2>/dev/null || true
}

robot_test_asr() {
  ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py \
    micphone_name:="$ASR_DEVICE" \
    asr_pub_topic_name:=/asr_text
}

robot_echo_asr() {
  ros2 topic echo /asr_text
}

robot_run_voice_llm() {
  ros2 launch hobot_llamacpp llama_llm.launch.py \
    audio_device:="$ASR_DEVICE" \
    llamacpp_gguf_model_file_name:="$QWEN_MODEL"
}

robot_run_museum_guide() {
  ros2 launch museum_guide museum_guide.launch.py config_file:="$ROBOT_WS/src/museum_guide/config/museum_guide.yaml"
}

robot_start_museum_demo() {
  "$ROBOT_WS/scripts/start_museum_demo.sh"
}

robot_stop_museum_demo() {
  "$ROBOT_WS/scripts/stop_museum_demo.sh"
}

robot_start_museum_demo_tmux() {
  "$ROBOT_WS/scripts/start_museum_demo_tmux.sh"
}

robot_stop_museum_demo_tmux() {
  "$ROBOT_WS/scripts/stop_museum_demo_tmux.sh"
}

robot_display_status() {
  "$ROBOT_WS/scripts/robot_display_ctl.sh" status "$@"
}

robot_display_recover() {
  "$ROBOT_WS/scripts/robot_display_ctl.sh" recover "$@"
}

robot_display_recover_hard() {
  "$ROBOT_WS/scripts/robot_display_ctl.sh" recover-hard "$@"
}

robot_display_restart_lightdm() {
  "$ROBOT_WS/scripts/robot_display_ctl.sh" restart-lightdm "$@"
}

robot_display_install_service() {
  "$ROBOT_WS/scripts/robot_display_ctl.sh" install-service "$@"
}

echo "[robot_ws] environment loaded"
echo "  ROBOT_WS=$ROBOT_WS"
echo "  ROBOT_AUDIO_ASR_DEVICE=$ROBOT_AUDIO_ASR_DEVICE"
echo "  ASR_DEVICE=$ASR_DEVICE"
echo "  ROBOT_AUDIO_PLAYBACK_DEVICE=$ROBOT_AUDIO_PLAYBACK_DEVICE"
echo "  PLAYBACK_DEVICE=$PLAYBACK_DEVICE"
echo "  QWEN_MODEL=$QWEN_MODEL"
echo "  workflow help: robot_workflow_help"
