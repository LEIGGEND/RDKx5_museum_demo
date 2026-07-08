#!/usr/bin/env bash
set -euo pipefail

ROBOT_WS="${ROBOT_WS:-/root/robot_ws}"
CONFIG_FILE="${ROBOT_AUDIO_CONFIG:-$ROBOT_WS/config/robot_audio.env}"
SYSTEMD_UNIT_SOURCE="$ROBOT_WS/systemd/robot-audio-apply.service"
SYSTEMD_UNIT_TARGET="/etc/systemd/system/robot-audio-apply.service"

usage() {
  cat <<'EOF'
Usage:
  robot_audio_ctl.sh status
  robot_audio_ctl.sh apply
  robot_audio_ctl.sh preflight
  robot_audio_ctl.sh devices
  robot_audio_ctl.sh resolve-device <asr|playback> [device]
  robot_audio_ctl.sh output <0-100>
  robot_audio_ctl.sh input <0-100>
  robot_audio_ctl.sh playback-device <alsa-device|robot_speaker>
  robot_audio_ctl.sh asr-device <alsa-device|robot_mic>
  robot_audio_ctl.sh install-service

Stable device examples:
  robot_audio_ctl.sh asr-device robot_mic
  robot_audio_ctl.sh playback-device robot_speaker
  robot_audio_ctl.sh asr-device plughw:CARD=duplexaudioi2s1,DEV=0
EOF
}

load_config() {
  if [ -f "$CONFIG_FILE" ]; then
    set -a
    source "$CONFIG_FILE"
    set +a
  fi

  : "${ASR_DEVICE:=robot_mic}"
  : "${PLAYBACK_DEVICE:=robot_speaker}"
  : "${ROBOT_AUDIO_ASR_CARD_NAME:=duplexaudioi2s1}"
  : "${ROBOT_AUDIO_PLAYBACK_CARD_NAME:=duplexaudio}"
  : "${ROBOT_AUDIO_ASR_DEV:=0}"
  : "${ROBOT_AUDIO_PLAYBACK_DEV:=0}"
  : "${ROBOT_AUDIO_WM8960_OUTPUT_PERCENT:=89}"
  : "${ROBOT_AUDIO_WM8960_PLAYBACK_PERCENT:=96}"
  : "${ROBOT_AUDIO_WM8960_PCM_MINUS_6DB:=off}"
  : "${ROBOT_AUDIO_WM8960_INPUT_PERCENT:=71}"
  : "${ROBOT_AUDIO_WM8960_ADC_PCM_PERCENT:=80}"
  : "${ROBOT_AUDIO_WM8960_INPUT_BOOST_PERCENT:=67}"
  : "${ROBOT_AUDIO_ES8326_OUTPUT_PERCENT:=90}"
  : "${ROBOT_AUDIO_ES8326_ADC_PERCENT:=75}"
  : "${ROBOT_AUDIO_ES8326_INPUT_PERCENT:=90}"
  : "${ROBOT_AUDIO_USB_MIC_INPUT_PERCENT:=3}"
  : "${ROBOT_AUDIO_USB_PCM_PERCENT:=35}"
}

device_from_card() {
  local card_name="$1"
  local device_index="$2"
  printf 'plughw:CARD=%s,DEV=%s\n' "$card_name" "$device_index"
}

resolve_device() {
  local role="$1"
  local device="$2"
  case "$device" in
    robot_mic|plug:robot_mic)
      device_from_card "$ROBOT_AUDIO_ASR_CARD_NAME" "$ROBOT_AUDIO_ASR_DEV"
      ;;
    robot_speaker|plug:robot_speaker)
      device_from_card "$ROBOT_AUDIO_PLAYBACK_CARD_NAME" "$ROBOT_AUDIO_PLAYBACK_DEV"
      ;;
    auto|auto:asr)
      if [ "$role" = "asr" ]; then
        device_from_card "$ROBOT_AUDIO_ASR_CARD_NAME" "$ROBOT_AUDIO_ASR_DEV"
      else
        device_from_card "$ROBOT_AUDIO_PLAYBACK_CARD_NAME" "$ROBOT_AUDIO_PLAYBACK_DEV"
      fi
      ;;
    auto:playback)
      device_from_card "$ROBOT_AUDIO_PLAYBACK_CARD_NAME" "$ROBOT_AUDIO_PLAYBACK_DEV"
      ;;
    *)
      printf '%s\n' "$device"
      ;;
  esac
}

resolved_asr_device() {
  resolve_device asr "$ASR_DEVICE"
}

resolved_playback_device() {
  resolve_device playback "$PLAYBACK_DEVICE"
}

save_config_value() {
  local key="$1"
  local value="$2"
  mkdir -p "$(dirname "$CONFIG_FILE")"
  touch "$CONFIG_FILE"
  if grep -q "^${key}=" "$CONFIG_FILE"; then
    sed -i "s|^${key}=.*|${key}=${value}|" "$CONFIG_FILE"
  else
    printf '%s=%s\n' "$key" "$value" >> "$CONFIG_FILE"
  fi
}

device_to_card() {
  local device="$1"
  if [[ "$device" =~ ^(plughw|hw):([0-9]+), ]]; then
    echo "hw:${BASH_REMATCH[2]}"
    return 0
  fi
  if [[ "$device" =~ ^(plughw|hw):CARD=([^,]+),DEV=([0-9]+)$ ]]; then
    echo "hw:${BASH_REMATCH[2]}"
    return 0
  fi
  if [[ "$device" =~ ^(plughw|hw):([^,]+),([0-9]+)$ ]]; then
    echo "hw:${BASH_REMATCH[2]}"
    return 0
  fi
  echo "Unsupported ALSA device format: $device" >&2
  return 1
}

device_card_ref() {
  local device="$1"
  if [[ "$device" =~ ^(plughw|hw):([0-9]+), ]]; then
    echo "${BASH_REMATCH[2]}"
    return 0
  fi
  if [[ "$device" =~ ^(plughw|hw):CARD=([^,]+),DEV=([0-9]+)$ ]]; then
    echo "${BASH_REMATCH[2]}"
    return 0
  fi
  if [[ "$device" =~ ^(plughw|hw):([^,]+),([0-9]+)$ ]]; then
    echo "${BASH_REMATCH[2]}"
    return 0
  fi
  echo "Unsupported ALSA device format: $device" >&2
  return 1
}

card_ref_in_list() {
  local card_ref="$1"
  local list="$2"
  if [[ "$card_ref" =~ ^[0-9]+$ ]]; then
    [[ "$list" == *"card $card_ref:"* ]]
    return $?
  fi
  [[ "$list" == *": $card_ref ["* ]]
}

show_devices() {
  echo "--- ALSA cards ---"
  cat /proc/asound/cards 2>/dev/null || true
  echo "--- capture devices ---"
  arecord -l 2>/dev/null || true
  echo "--- playback devices ---"
  aplay -l 2>/dev/null || true
}

validate_stream_device() {
  local role="$1"
  local device="$2"
  local card_ref stream_list
  card_ref="$(device_card_ref "$device")"
  case "$role" in
    asr)
      stream_list="$(arecord -l 2>/dev/null || true)"
      ;;
    playback)
      stream_list="$(aplay -l 2>/dev/null || true)"
      ;;
    *)
      echo "Unknown audio role: $role" >&2
      return 1
      ;;
  esac
  if ! card_ref_in_list "$card_ref" "$stream_list"; then
    echo "Missing $role ALSA device: $device" >&2
    echo "Resolved card reference: $card_ref" >&2
    show_devices >&2
    return 1
  fi
}

preflight() {
  local playback_device capture_device
  playback_device="$(resolved_playback_device)"
  capture_device="$(resolved_asr_device)"
  validate_stream_device asr "$capture_device"
  validate_stream_device playback "$playback_device"
  printf 'Audio preflight OK\n'
  printf '  ASR_DEVICE=%s -> %s\n' "$ASR_DEVICE" "$capture_device"
  printf '  PLAYBACK_DEVICE=%s -> %s\n' "$PLAYBACK_DEVICE" "$playback_device"
}

detect_profile() {
  local card="$1"
  if amixer -D "$card" sget 'Speaker' >/dev/null 2>&1; then
    echo "wm8960"
  elif amixer -D "$card" sget 'DAC' >/dev/null 2>&1; then
    echo "es8326"
  elif amixer -D "$card" sget 'Mic' >/dev/null 2>&1; then
    echo "usb_mic"
  else
    echo "unknown"
  fi
}

validate_percent() {
  local value="$1"
  if ! [[ "$value" =~ ^[0-9]+$ ]] || [ "$value" -lt 0 ] || [ "$value" -gt 100 ]; then
    echo "Percent must be an integer between 0 and 100: $value" >&2
    exit 1
  fi
}

control_summary() {
  local card="$1"
  local control="$2"
  local output line percent db state result
  output="$(amixer -D "$card" sget "$control" 2>/dev/null || true)"
  [ -n "$output" ] || return 1
  line="$(printf '%s\n' "$output" | grep -E -m1 '\[[0-9]+%\]|\[(on|off)\]|Item0:' || true)"
  if [ -z "$line" ]; then
    printf '%s\n' "$control"
    return 0
  fi
  percent="$(printf '%s\n' "$line" | grep -oE '\[[0-9]+%\]' | head -1 | tr -d '[]' || true)"
  db="$(printf '%s\n' "$line" | grep -oE '\[[^]]*dB\]' | head -1 | tr -d '[]' || true)"
  state="$(printf '%s\n' "$line" | grep -oE '\[(on|off)\]' | head -1 | tr -d '[]' || true)"
  if [[ "$line" == *"Item0:"* ]]; then
    state="$(printf '%s' "$line" | sed 's/^.*Item0: //')"
  fi
  result="$control"
  [ -n "$percent" ] && result+="=$percent"
  [ -n "$db" ] && result+=" $db"
  [ -n "$state" ] && result+=" $state"
  printf '%s\n' "$result"
}

apply_wm8960_output() {
  local card="$1"
  amixer -D "$card" sset 'Playback' "${ROBOT_AUDIO_WM8960_PLAYBACK_PERCENT}%,${ROBOT_AUDIO_WM8960_PLAYBACK_PERCENT}%" >/dev/null
  amixer -D "$card" sset 'Speaker' "${ROBOT_AUDIO_WM8960_OUTPUT_PERCENT}%,${ROBOT_AUDIO_WM8960_OUTPUT_PERCENT}%" >/dev/null
  amixer -D "$card" sset 'PCM Playback -6dB' "$ROBOT_AUDIO_WM8960_PCM_MINUS_6DB" >/dev/null || true
  amixer -D "$card" sset 'Left Output Mixer PCM' on >/dev/null || true
  amixer -D "$card" sset 'Right Output Mixer PCM' on >/dev/null || true
}

apply_wm8960_input() {
  local card="$1"
  amixer -D "$card" sset 'Capture' "${ROBOT_AUDIO_WM8960_INPUT_PERCENT}%,${ROBOT_AUDIO_WM8960_INPUT_PERCENT}%" cap >/dev/null
  amixer -D "$card" sset 'ADC PCM' "${ROBOT_AUDIO_WM8960_ADC_PCM_PERCENT}%,${ROBOT_AUDIO_WM8960_ADC_PCM_PERCENT}%" >/dev/null || true
  amixer -D "$card" sset 'Left Boost Mixer LINPUT1' on >/dev/null || true
  amixer -D "$card" sset 'Right Boost Mixer RINPUT1' on >/dev/null || true
  amixer -D "$card" sset 'Left Input Mixer Boost' on >/dev/null || true
  amixer -D "$card" sset 'Right Input Mixer Boost' on >/dev/null || true
  amixer -D "$card" sset 'Left Input Boost Mixer LINPUT1' "${ROBOT_AUDIO_WM8960_INPUT_BOOST_PERCENT}%" >/dev/null || true
  amixer -D "$card" sset 'Right Input Boost Mixer RINPUT1' "${ROBOT_AUDIO_WM8960_INPUT_BOOST_PERCENT}%" >/dev/null || true
}

apply_es8326_output() {
  local card="$1"
  for control in DAC HPL HPR SPKL SPKR; do
    amixer -D "$card" sset "$control" "${ROBOT_AUDIO_ES8326_OUTPUT_PERCENT}%" >/dev/null || true
  done
  amixer -D "$card" sset 'HPVol SPKVol' 'HPVOL: HPL+HPR, SPKVOL: SPKL+SPKR' >/dev/null || true
}

apply_es8326_input() {
  local card="$1"
  amixer -D "$card" sset 'ADC' "${ROBOT_AUDIO_ES8326_ADC_PERCENT}%" >/dev/null || true
  amixer -D "$card" sset 'ADC PGA Gain' "${ROBOT_AUDIO_ES8326_INPUT_PERCENT}%" >/dev/null || true
  amixer -D "$card" sset 'ALC' off >/dev/null || true
}

apply_usb_mic_input() {
  local card="$1"
  amixer -D "$card" sset 'Mic' "${ROBOT_AUDIO_USB_MIC_INPUT_PERCENT}%" cap >/dev/null || true
}

apply_usb_mic_output() {
  local card="$1"
  amixer -D "$card" sset 'PCM' "${ROBOT_AUDIO_USB_PCM_PERCENT}%" >/dev/null || true
}

apply_playback_profile() {
  local card="$1"
  local profile="$2"
  case "$profile" in
    wm8960) apply_wm8960_output "$card" ;;
    es8326) apply_es8326_output "$card" ;;
    usb_mic) apply_usb_mic_output "$card" ;;
    *) echo "Unsupported playback profile on $card: $profile" >&2 ;;
  esac
}

apply_capture_profile() {
  local card="$1"
  local profile="$2"
  case "$profile" in
    wm8960) apply_wm8960_input "$card" ;;
    es8326) apply_es8326_input "$card" ;;
    usb_mic) apply_usb_mic_input "$card" ;;
    *) echo "Unsupported capture profile on $card: $profile" >&2 ;;
  esac
}

show_status() {
  local playback_device capture_device playback_card capture_card playback_profile capture_profile
  playback_device="$(resolved_playback_device)"
  capture_device="$(resolved_asr_device)"
  playback_card="$(device_to_card "$playback_device")"
  capture_card="$(device_to_card "$capture_device")"
  playback_profile="$(detect_profile "$playback_card")"
  capture_profile="$(detect_profile "$capture_card")"

  printf 'Playback device: %s -> %s -> %s (%s)\n' "$PLAYBACK_DEVICE" "$playback_device" "$playback_card" "$playback_profile"
  case "$playback_profile" in
    wm8960)
      printf '  %s\n' "$(control_summary "$playback_card" 'Speaker')"
      printf '  %s\n' "$(control_summary "$playback_card" 'Playback')"
      printf '  %s\n' "$(control_summary "$playback_card" 'Headphone')"
      printf '  %s\n' "$(control_summary "$playback_card" 'PCM Playback -6dB')"
      ;;
    es8326)
      printf '  %s\n' "$(control_summary "$playback_card" 'DAC')"
      printf '  %s\n' "$(control_summary "$playback_card" 'SPKL')"
      printf '  %s\n' "$(control_summary "$playback_card" 'SPKR')"
      printf '  %s\n' "$(control_summary "$playback_card" 'HPL')"
      printf '  %s\n' "$(control_summary "$playback_card" 'HPR')"
      ;;
    usb_mic)
      printf '  %s\n' "$(control_summary "$playback_card" 'PCM')"
      ;;
  esac

  printf 'Capture device: %s -> %s -> %s (%s)\n' "$ASR_DEVICE" "$capture_device" "$capture_card" "$capture_profile"
  case "$capture_profile" in
    wm8960)
      printf '  %s\n' "$(control_summary "$capture_card" 'Capture')"
      printf '  %s\n' "$(control_summary "$capture_card" 'ADC PCM')"
      printf '  %s\n' "$(control_summary "$capture_card" 'Left Input Boost Mixer LINPUT1')"
      printf '  %s\n' "$(control_summary "$capture_card" 'Right Input Boost Mixer RINPUT1')"
      ;;
    es8326)
      printf '  %s\n' "$(control_summary "$capture_card" 'ADC')"
      printf '  %s\n' "$(control_summary "$capture_card" 'ADC PGA Gain')"
      ;;
    usb_mic)
      printf '  %s\n' "$(control_summary "$capture_card" 'Mic')"
      ;;
  esac
}

set_output_percent() {
  local playback_device playback_card playback_profile percent
  percent="$1"
  validate_percent "$percent"
  playback_device="$(resolved_playback_device)"
  playback_card="$(device_to_card "$playback_device")"
  playback_profile="$(detect_profile "$playback_card")"
  case "$playback_profile" in
    wm8960) save_config_value ROBOT_AUDIO_WM8960_OUTPUT_PERCENT "$percent" ;;
    es8326) save_config_value ROBOT_AUDIO_ES8326_OUTPUT_PERCENT "$percent" ;;
    usb_mic) save_config_value ROBOT_AUDIO_USB_PCM_PERCENT "$percent" ;;
    *) echo "No output volume control mapped for $PLAYBACK_DEVICE ($playback_profile)" >&2; exit 1 ;;
  esac
  load_config
  apply_playback_profile "$playback_card" "$playback_profile"
  show_status
}

set_input_percent() {
  local capture_device capture_card capture_profile percent
  percent="$1"
  validate_percent "$percent"
  capture_device="$(resolved_asr_device)"
  capture_card="$(device_to_card "$capture_device")"
  capture_profile="$(detect_profile "$capture_card")"
  case "$capture_profile" in
    wm8960) save_config_value ROBOT_AUDIO_WM8960_INPUT_PERCENT "$percent" ;;
    es8326) save_config_value ROBOT_AUDIO_ES8326_INPUT_PERCENT "$percent" ;;
    usb_mic) save_config_value ROBOT_AUDIO_USB_MIC_INPUT_PERCENT "$percent" ;;
    *) echo "No input volume control mapped for $ASR_DEVICE ($capture_profile)" >&2; exit 1 ;;
  esac
  load_config
  apply_capture_profile "$capture_card" "$capture_profile"
  show_status
}

set_playback_device() {
  local device="$1"
  device_to_card "$(resolve_device playback "$device")" >/dev/null
  save_config_value PLAYBACK_DEVICE "$device"
  load_config
  apply
}

set_asr_device() {
  local device="$1"
  device_to_card "$(resolve_device asr "$device")" >/dev/null
  save_config_value ASR_DEVICE "$device"
  load_config
  apply
}

install_service() {
  if [ ! -f "$SYSTEMD_UNIT_SOURCE" ]; then
    echo "Missing service template: $SYSTEMD_UNIT_SOURCE" >&2
    exit 1
  fi
  install -m 644 "$SYSTEMD_UNIT_SOURCE" "$SYSTEMD_UNIT_TARGET"
  systemctl daemon-reload
  systemctl enable robot-audio-apply.service
  systemctl restart robot-audio-apply.service
  systemctl status robot-audio-apply.service --no-pager
}

apply() {
  local playback_device capture_device playback_card capture_card playback_profile capture_profile
  playback_device="$(resolved_playback_device)"
  capture_device="$(resolved_asr_device)"
  playback_card="$(device_to_card "$playback_device")"
  capture_card="$(device_to_card "$capture_device")"
  playback_profile="$(detect_profile "$playback_card")"
  capture_profile="$(detect_profile "$capture_card")"
  apply_playback_profile "$playback_card" "$playback_profile"
  apply_capture_profile "$capture_card" "$capture_profile"
  show_status
}

main() {
  local command="${1:-status}"
  load_config
  case "$command" in
    status)
      show_status
      ;;
    apply)
      apply
      ;;
    preflight)
      preflight
      ;;
    devices)
      show_devices
      ;;
    resolve-device)
      [ $# -ge 2 ] && [ $# -le 3 ] || { usage; exit 1; }
      case "$2" in
        asr) resolve_device asr "${3:-$ASR_DEVICE}" ;;
        playback) resolve_device playback "${3:-$PLAYBACK_DEVICE}" ;;
        *) usage; exit 1 ;;
      esac
      ;;
    output)
      [ $# -eq 2 ] || { usage; exit 1; }
      set_output_percent "$2"
      ;;
    input)
      [ $# -eq 2 ] || { usage; exit 1; }
      set_input_percent "$2"
      ;;
    playback-device)
      [ $# -eq 2 ] || { usage; exit 1; }
      set_playback_device "$2"
      ;;
    asr-device)
      [ $# -eq 2 ] || { usage; exit 1; }
      set_asr_device "$2"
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
