# Museum guide runbook

Load the workspace environment:

```bash
cd /root/robot_ws
source envs.sh
```

One-command startup:

```bash
cd /root/robot_ws
source envs.sh
source install/setup.bash
robot_start_museum_demo
```

Tmux startup is recommended when `tmux` is available because every node gets its own window:

```bash
cd /root/robot_ws
source envs.sh
source install/setup.bash
robot_start_museum_demo_tmux
tmux attach -t museum_demo
```

On a fresh environment, install required runtime dependencies first:

```bash
apt install -y tmux
python3 -m pip install openai
```

`matcha_tts` uses the ONNX model assets bundled in `src/matcha_tts`, and its Python runtime needs `sherpa-onnx` available:

```bash
python3 -m pip install sherpa-onnx
```

Inside tmux, useful keys:

```text
Ctrl-b n   next window
Ctrl-b p   previous window
Ctrl-b w   choose window
Ctrl-b d   detach, keep demo running
```

Stop the tmux demo:

```bash
robot_stop_museum_demo_tmux
```

The tmux launcher now defaults to takeover cleanup. Before starting,
it clears stale demo-owned `matcha_tts`, `sensevoice_ros2`,
`museum_guide`, `originbot_navigation`,
`museum_navigation_manager`, `museum_ui`, and Chromium processes so
old runs do not keep ALSA playback busy or keep port `8765` bound. If
you intentionally want to keep a panel-managed UI/kiosk process alive,
start with:

```bash
MUSEUM_DEMO_TAKEOVER=0 MUSEUM_UI_TAKEOVER=0 robot_start_museum_demo_tmux
```

If TTS reports `alsa_device_init ... failed ret = -16` or UI reports
`Address already in use`, first run:

```bash
robot_stop_museum_demo_tmux
ss -ltnp 'sport = :8765'
fuser -v /dev/snd/*
```

The tmux session now starts `matcha_tts`, `sensevoice_ros2`,
`museum_guide`, the navigation base wrapper,
`museum_navigation_manager(executor_type:=nav2)`, and the stereo
pointing stack as dedicated windows. Optional `museum_ui`, kiosk, and
`ui-state` windows can still be enabled through env vars, but they now
default to off and are omitted entirely from the session unless enabled.
Logs are written to:

```text
/root/robot_ws/log/museum_demo/
```

The tmux demo path now starts the navigation base with scan-based collision
monitoring enabled by default. This keeps the existing Nav2 rerouting behavior
and adds the `cmd_vel_nav -> cmd_vel` slowdown/stop safety clamp from
`dynamic_obstacle_avoidance`.

To get the older nav-base startup without the collision monitor, override:

```bash
MUSEUM_NAV_ENABLE_COLLISION_MONITOR=0 robot_start_museum_demo_tmux
```

To test a temporary collision-monitor tuning file without changing the default
package config:

```bash
MUSEUM_NAV_COLLISION_MONITOR_PARAMS_FILE=/root/robot_ws/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml \
  robot_start_museum_demo_tmux
```

The launcher uses the source YAML directly:

```text
/root/robot_ws/src/museum_guide/config/museum_guide.yaml
```

So editing the API key in that file takes effect on the next restart without rebuilding.

Stop everything launched by the script:

```bash
robot_stop_museum_demo
```

If you need to skip the integrated navigation base or manager during an
experiment, start tmux with:

```bash
START_NAV_BASE=0 START_NAV_MANAGER=0 robot_start_museum_demo_tmux
```

The default integrated session is intended for end-to-end voice-guided
navigation testing. After attaching, the default windows are:

```text
tts        matcha_tts playback
asr        sensevoice_ros2 microphone -> /asr_text
guide      museum_guide voice + exhibit logic
nav-base   originbot_navigation wrapper and navigation log tail
nav-manager museum_navigation_manager in nav2 mode
```

If you want the browser/UI stack during a session, enable it explicitly:

```bash
START_MUSEUM_UI=1 START_MUSEUM_KIOSK=1 START_MUSEUM_UI_STATE=1 robot_start_museum_demo_tmux
```

Live navigation still depends on Nav2 runtime readiness. The nav-base
window will print the existing AMCL guidance from
`start_originbot_navigation.sh`; wait until localization is valid before
sending a real navigation goal.

## Compact voice-coordination MVP

`museum_guide` publishes narration busy state on:

```bash
ros2 topic echo /museum_guide/tts_busy
```

Multi-turn exhibit dialog state is exposed on:

```bash
ros2 topic echo /museum_guide/dialog_state
ros2 topic echo /museum_guide/dialog_active
```

The device-level interaction state is now exposed separately from navigation:

```bash
ros2 topic echo /museum_guide/device_state
```

`state` is one of `IDLE`, `MOVING`, `ARRIVED`, or `SPEAKING`. Navigation still
publishes only navigation phases on `/museum_navigation/status`; `SPEAKING` is
owned by `museum_guide`. Manual speaking starts through one shared command:

```bash
ros2 topic pub --once /museum_guide/start_speaking std_msgs/msg/String "{data: 'current_exhibit'}"
```

The command is accepted only when `/museum_guide/device_state` reports
`state=ARRIVED` and `can_start_speaking=true`. Kiosk and touch-panel controls use
this same command path.

In the current demo YAML, arrival now auto-starts the intro for a simpler
recording flow, so the shared `start-speaking` command is mainly a fallback for
manual testing or for configurations that turn auto-start back off.

The guide now uses these device-state interaction rules:

- `IDLE`: ASR follows the wake/direct-input path. A wake phrase opens the follow-up window, and only the next utterance is treated as the command or question.
- `MOVING`: ASR is ignored.
- `ARRIVED`: in the current demo YAML, arrival immediately auto-starts the intro instead of waiting for a kiosk confirmation click. If auto-start is disabled in another config, the older kiosk confirmation flow still applies.
- `SPEAKING`: exhibit-related follow-up questions and dialog-exit phrases are accepted. For the current demo YAML, the guide session no longer auto-expires on the short dialog timeout, so follow-up dialogue stays available for recording.

Guide-session exit command:

```bash
ros2 topic pub --once /museum_guide/end_speaking std_msgs/msg/String "{data: 'current_exhibit'}"
```

Current TTS-facing normalization rules are enforced both in prompt instructions and post-processing:

- Arabic numerals are converted to Chinese spoken forms.
- `cm / kg / g / m` are converted to `厘米 / 千克 / 克 / 米`.
- Example: `1965年` -> `一九六五年`, `832.84 kg` -> `八百三十二点八四千克`.

During exhibit narration, ASR question handling is ignored by
`museum_guide`. Outside narration, the guide now defaults to a
sleeping state: visitors must first say a configured wake phrase such
as `你好地瓜` or `地瓜`.

Wake handling is now **always two-step**:

- Any utterance that contains a wake phrase is treated as wake only.
- The robot replies with a wake acknowledgement.
- After the acknowledgement TTS finishes, a short follow-up window opens.
- The next utterance carries the real command or question.

Inline `wake + command` is no longer executed in the same sentence.

Smoke-test the core demo path without the camera by publishing topic
messages manually:

```bash
cd /root/robot_ws
source envs.sh
source install/setup.bash

# In terminal 1
ros2 launch museum_guide museum_guide.launch.py \
  config_file:=/root/robot_ws/src/museum_guide/config/museum_guide.yaml

# In terminal 2, watch narration busy state
ros2 topic echo /museum_guide/tts_busy

# Record a pointed exhibit candidate. This alone does not start narration.
ros2 topic pub --once /sign std_msgs/msg/String "{data: 'exhibit_003'}"

# Pointing + qualifying ASR starts the existing SPEAKING intro path without a wake word.
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '给我讲解一下这个展品'}"

# After busy=false, direct follow-up question should be accepted
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '它为什么这么重'}"

# Wake-first path: acknowledgement first, question second
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '你好地瓜'}"
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '它是什么年代的'}"

# Inline wake+command no longer executes in the same sentence; this only wakes.
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '你好地瓜带我去后母戊鼎'}"

# The real navigation request must come in the next utterance.
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '带我去后母戊鼎'}"

# Simulate navigation arrival and the new guide-confirm prompt.
ros2 topic pub --once /museum_navigation/arrival_event std_msgs/msg/String \
  "{data: '{\"exhibit_id\": \"exhibit_003\", \"arrival_kind\": \"mock\"}'}"

# Trigger the intro manually after arrival.
ros2 topic pub --once /museum_guide/start_speaking std_msgs/msg/String \
  "{data: 'current_exhibit'}"

# End the guide session and force device state back to IDLE.
ros2 topic pub --once /museum_guide/end_speaking std_msgs/msg/String \
  "{data: 'current_exhibit'}"

# Minimal assistant demo phrases. To test no-context behavior, run
# these before any arrival event or after restarting museum_guide.
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '你能做什么'}"
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '你好地瓜'}"
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '带我去后母戊鼎'}"
```

First-wave non-exhibit behavior is intentionally bounded:

- Capability-intro phrases return a short fixed capability response.
- Navigation phrases only support registered exhibit destinations and
  return a fixed unsupported-destination fallback otherwise.
- Exhibit-specific follow-up questions without a current exhibit return
  a fixed prompt asking the visitor to scan or select an exhibit first.
- On navigation arrival, `museum_navigation_manager` publishes
  `/museum_navigation/arrival_event`; in the current demo YAML,
  `museum_guide` auto-starts the exhibit introduction immediately for a
  lower-friction demo flow.

### Editing voice phrases

The list-style YAML parameters are read dynamically; they are not
limited to the first three entries. You can add or remove entries under
`wake_keywords`, `wake_ack_texts`, `capability_patterns`, and
`navigation_request_patterns`, then restart `museum_guide` for the
change to take effect. Wake detection now uses contains matching, so a
single `瓜` can wake the guide, and a bare wake phrase opens a timed
window for the next user utterance.

Tune the wake window with:

```yaml
wake_active_window_sec: 8.0
```

The singular exhibit fields such as `exhibit_id`, `exhibit_name`,
`exhibit_file`, and `fallback_intro` are kept for
backward compatibility and fallback defaults. In the current
multi-exhibit demo, the primary source of exhibit data is the list set:
`exhibit_ids`, `exhibit_names`, `exhibit_files`, `exhibit_aliases`,
and `fallback_intros`.

## Optional museum-pointing selector

There are now two default startup stories:

- `robot_start_museum_demo` (non-tmux) keeps the old opt-in behavior for
  pointing.
- `robot_start_museum_demo_tmux` now starts the full non-UI pointing stack by
  default: selector, StereoNet, hand landmark detection, the `/mono2d_input_jpeg`
  encoder, websocket display, and the forwarded camera TF bridge.

To disable pointing on the tmux path and get the older voice+nav-only bringup:

```bash
MUSEUM_POINTING=0 robot_start_museum_demo_tmux
```

The tmux wrapper now also supports independent voice-window control:

```bash
START_TTS=0 robot_start_museum_demo_tmux
START_ASR=0 robot_start_museum_demo_tmux
START_GUIDE=0 robot_start_museum_demo_tmux
```

Those switches only control the tmux windows/processes for:

- `tts` -> `matcha_tts`
- `asr` -> `sensevoice_ros2`
- `guide` -> `museum_guide`

On the non-tmux path, the stereo arm-pointing selector is still opt-in. The
default startup path there is now: TTS, ASR, camera, and `museum_guide` only.
No pointing process, no extra exhibit-forwarding path, and no extra debug topic.

Enable the selector (and the launch wiring that goes with it):

```bash
MUSEUM_POINTING=1 robot_start_museum_demo
```

This passes `enable_pointing:=true` into
`museum_pointing_selector/museum_pointing_selector_full.launch.py`,
which is the same launch file Task 8 added. The selector
publishes `/museum_pointing/debug`, publishes structured per-frame selection on
`/museum_pointing/selection`, and only forwards stable confirmed exhibits to
`/sign`. `museum_guide` now prefers `/museum_pointing/selection` for its
short-lived pointed-exhibit window:

- `CANDIDATE` and `CONFIRMED` refresh the pointed hint when confidence is high enough.
- `AMBIGUOUS` clears the hint instead of forcing a wrong exhibit.
- `/sign` remains the stable fallback path and still carries only confirmed hits.

Pointing alone still does not autoplay narration. A qualifying ASR utterance
during that pointed window enters the existing `SPEAKING` intro flow for the
selected exhibit. When pointing is on but the heavier bringups are not, the
selector assumes stereo and hand-landmark topics are already being published by
an out-of-band process.

Two extra opt-in flags are available only when `MUSEUM_POINTING=1` on the
non-tmux path:

```bash
# also bring up hobot_stereonet via the selector's full launch
MUSEUM_POINTING=1 MUSEUM_POINTING_START_STEREO=1 robot_start_museum_demo

# also bring up TROS hand_lmk_detection (avoid if you already run
# the detector separately; double-spawning it is not supported)
MUSEUM_POINTING=1 MUSEUM_POINTING_START_DETECTOR=1 robot_start_museum_demo
```

Stop the pointing flow without touching the rest of the museum
demo. This only kills the selector and any optional
stereonet / hand-lmk-detection bringups the selector was started
with; tts/asr/camera/museum_guide keep running.

```bash
/root/robot_ws/scripts/stop_museum_pointing.sh
```

If you also started stereonet / hand-lmk_detection via the flags
above, pass the same flags to the stop script so it cleans up the
optional bringups too:

```bash
MUSEUM_POINTING_START_STEREO=1 \
MUSEUM_POINTING_START_DETECTOR=1 \
  /root/robot_ws/scripts/stop_museum_pointing.sh
```

The stop script is safe to run when pointing is disabled: the
shared pid file has no `pointing` entry, no ros2 launch matches the
single-instance guard patterns, and the script prints
`museum pointing is not running; nothing to stop` and exits 0.

### Recommended live bringup path

For a controlled live demo with stereo pointing live, bring the
bringups up in this order so the selector never sees a missing-TF
or missing-topic startup race:

1. Start the legacy museum demo first (TTS, ASR, camera, QR,
   `museum_guide`) and confirm `/museum_guide/device_state` is healthy.

   ```bash
   robot_start_museum_demo
   ```

2. Verify the runtime has the topics the selector consumes. The
   v1 reuse-first assumption is that an already-running detector is
   publishing `/hobot_hand_lmk_detection` and (if used) stereo is
   publishing on `/StereoNetNode/*`. The selector's debug topic
   reports the missing-input state explicitly when these are not
   available.

3. Start the pointing selector, opting in to the optional
   bringups only if they are not already running.

   ```bash
   # reuse-first: selector only, assume detector/stereo are up
MUSEUM_POINTING=1 robot_start_museum_demo
# OR also bring up the optional bringups in one command
MUSEUM_POINTING=1 MUSEUM_POINTING_START_STEREO=1 \
  robot_start_museum_demo
```

The current stereo mount is upright. If you bring up the split stereo pipeline
manually before starting the selector, use the local no-rotation defaults:

```bash
cd /root/robot_ws
source envs.sh
bash stereo/run_cam.sh
bash stereo/run_stereo.sh --use_mipi_cam False
```

4. Watch the debug topic for a confirmed hit before trusting a
   forwarded `/sign` payload:

   ```bash
   ros2 topic echo /museum_pointing/debug
   ```

5. To stop pointing without disturbing the rest of the demo, use
   the companion stop script (see above). To stop the whole museum
   demo, use the legacy `robot_stop_museum_demo`.

Install the OpenAI-compatible Python client if it is not already available:

```bash
pip3 install openai
```

Configure the Alibaba Cloud OpenAI-compatible gateway in:

```text
/root/robot_ws/src/museum_guide/config/museum_guide.yaml
```

Use one of these two forms. Direct YAML form:

```yaml
api_key: "sk-your-key"
api_key_env: DASHSCOPE_API_KEY
```

Environment variable form:

```yaml
api_key: ""
api_key_env: DASHSCOPE_API_KEY
```

Then export:

```bash
export DASHSCOPE_API_KEY="your-key-here"
```

`api_key_env` is the environment variable name, not the API key value.

Gateway smoke test without printing the secret:

```bash
python3 - <<'PY'
from pathlib import Path
from openai import OpenAI

path = Path('/root/robot_ws/src/museum_guide/config/museum_guide.yaml')
config = {}
for line in path.read_text(encoding='utf-8').splitlines():
    stripped = line.strip()
    if stripped.startswith(('api_key:', 'base_url:', 'model:')):
        key, value = stripped.split(':', 1)
        config[key] = value.strip().strip('"\'')

client = OpenAI(
    api_key=config['api_key'],
    base_url=config['base_url'],
    timeout=20.0,
)
completion = client.chat.completions.create(
    model=config.get('model', 'qwen-plus'),
    messages=[
        {'role': 'system', 'content': 'You are a helpful assistant.'},
        {'role': 'user', 'content': '请用一句中文回答：你是谁？'},
    ],
)
content = completion.choices[0].message.content or ''
print('gateway_ok=True')
print('content_length=' + str(len(content)))
print('content_preview=' + content[:80].replace('\n', ' '))
PY
```

Long model replies are split before TTS. Tunable parameters:

```yaml
max_tts_segment_chars: 90
tts_chars_per_second: 4.5
tts_segment_pause_sec: 0.8
```

The node prefers sentence-ending punctuation, then comma-like punctuation, and only hard-splits text when a single sentence is still too long.

During TTS playback, `museum_guide` ignores ASR text to avoid the speaker audio being recognized as a new user question. The guard window is controlled by:

```yaml
asr_resume_margin_sec: 1.5
```

Unified audio control:

```bash
robot_audio_status
robot_audio_preflight
robot_audio_apply
robot_audio_output 80
robot_audio_input 70
```

What actually decides the demo audio path is now:

```text
1. /etc/systemd/system/wm8960-soundcard.service initializes the WM8960 codec path at boot
2. config/robot_audio.env selects logical ASR_DEVICE and PLAYBACK_DEVICE names
3. envs.sh resolves those names to stable ALSA card names for ROS launch arguments
4. scripts/robot_audio_ctl.sh preflight fails startup early if the named devices are missing
5. scripts/robot_audio_ctl.sh apply sets the final mixer levels for the active devices
```

The demo launchers run audio preflight and `robot_audio_apply`
automatically before TTS/ASR startup. This prevents a demo from silently
starting on the wrong numeric card after ALSA card indexes drift.

Current default profile in `config/robot_audio.env`:

```text
ASR_DEVICE=robot_mic
PLAYBACK_DEVICE=robot_speaker
ROBOT_AUDIO_ASR_CARD_NAME=E3
ROBOT_AUDIO_PLAYBACK_CARD_NAME=E3
ROBOT_AUDIO_USB_PCM_PERCENT=35
ROBOT_AUDIO_USB_MIC_INPUT_PERCENT=100
```

After `source envs.sh`, the ROS-facing variables are resolved to stable
ALSA card names, for example:

```bash
echo "$ROBOT_AUDIO_ASR_DEVICE -> $ASR_DEVICE"
echo "$ROBOT_AUDIO_PLAYBACK_DEVICE -> $PLAYBACK_DEVICE"
```

If hardware changes, update the card-name mapping, not the numeric card
index:

```bash
robot_audio_devices
# edit ROBOT_AUDIO_ASR_CARD_NAME or ROBOT_AUDIO_PLAYBACK_CARD_NAME in config/robot_audio.env
source envs.sh
robot_audio_preflight
```

For the current E3 microphone and speaker, direct raw record and playback checks are:

```bash
arecord -D plughw:CARD=E3,DEV=0 -f S16_LE -r 16000 -c 1 -d 5 /tmp/e3_test.wav
aplay -D plughw:CARD=E3,DEV=0 /tmp/e3_test.wav
```

If the speaker is still too loud, lower it further with a single percentage command:

```bash
robot_audio_output 75
```

When playback is mapped to the E3 USB speaker, `robot_audio_output` updates the
E3 `PCM` playback control and persists it to `ROBOT_AUDIO_USB_PCM_PERCENT`.

If ASR is too quiet or too loud:

```bash
robot_audio_input 65
```

Install the boot-time profile apply service:

```bash
/root/robot_ws/scripts/robot_audio_ctl.sh install-service
systemctl status robot-audio-apply.service --no-pager
```

The tmux and non-tmux launchers default to a camera-only launch file for QR decoding:

```text
/root/dev_ws/src/originbot_bringup/launch/camera.launch.py
```

This publishes `/image` without starting `mono2d_body_detection` or websocket. If you need a different camera launch file, set:

```bash
CAMERA_LAUNCH_FILE=/path/to/camera.launch.py robot_start_museum_demo_tmux
```

Build the package:

```bash
colcon build --packages-select museum_guide
source install/setup.bash
```

Start TTS:

```bash
ros2 run matcha_tts matcha_tts --ros-args -p playback_device:=$PLAYBACK_DEVICE
```

Start ASR:

```bash
ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py \
  micphone_name:=$ASR_DEVICE \
  asr_pub_topic_name:=/asr_text
```

Start the museum guide manager:

```bash
ros2 launch museum_guide museum_guide.launch.py
```

Smoke test without camera or microphone:

```bash
ros2 topic pub --once /museum_navigation/arrival_event std_msgs/msg/String "{data: '{\"exhibit_id\": \"exhibit_001\", \"arrival_kind\": \"mock\"}'}"
ros2 topic pub --once /museum_guide/start_speaking std_msgs/msg/String "{data: 'current_exhibit'}"
ros2 topic echo /tts_text
```

Multi-exhibit IDs currently configured in `museum_guide.yaml`:

```text
exhibit_001 -> 越王勾践剑
exhibit_002 -> 三星堆金面铜人像
exhibit_003 -> 后母戊鼎
```

You can test the configured exhibits directly:

```bash
ros2 topic pub --once /museum_navigation/arrival_event std_msgs/msg/String "{data: '{\"exhibit_id\": \"exhibit_002\", \"arrival_kind\": \"mock\"}'}"
ros2 topic pub --once /museum_navigation/arrival_event std_msgs/msg/String "{data: '{\"exhibit_id\": \"exhibit_003\", \"arrival_kind\": \"mock\"}'}"
```

After one exhibit becomes current through arrival/start-speaking, ASR questions use that exhibit's Markdown file as the active context until another exhibit becomes current.

Then test a question:

```bash
ros2 topic pub --once /asr_text std_msgs/msg/String "{data: '它为什么两千多年不生锈'}"
```

Expected flow:

```text
/museum_navigation/arrival_event or /asr_text -> museum_guide -> Alibaba OpenAI-compatible gateway -> /tts_text -> matcha_tts
```

If the API key is empty or the gateway fails, `museum_guide` falls back to the active exhibit's local introduction so the demo can continue.

Streaming benchmark topics now available:

```text
/museum_guide/benchmark_request
/museum_guide/latency_trace
/museum_guide/tts_trace
/matcha_tts/playback_trace
```

Run the integrated benchmark with Matcha playback enabled:

```bash
cd /root/robot_ws
source envs.sh
ros2 run matcha_tts matcha_tts --ros-args -p playback_device:=$PLAYBACK_DEVICE
```

In another terminal, start the guide node:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch museum_guide museum_guide.launch.py config_file:=/root/robot_ws/src/museum_guide/config/museum_guide.yaml
```

Then run a buffered baseline:

```bash
cd /root/robot_ws
source envs.sh
ros2 run museum_guide museum_guide_stream_benchmark --ros-args -p repeats:=5 -p exhibit_id:=exhibit_001 -p streaming_enabled:=false
```

And a streaming comparison:

```bash
cd /root/robot_ws
source envs.sh
ros2 run museum_guide museum_guide_stream_benchmark --ros-args -p repeats:=5 -p exhibit_id:=exhibit_001 -p streaming_enabled:=true
```

The benchmark runner publishes test requests to `/museum_guide/benchmark_request` and prints per-run plus summary timing for:

```text
command_received -> request_started
request_started -> first_stream_chunk or full_response_received
first_stream_chunk/full_response_received -> first_tts_publish
first_tts_publish -> audio_playback_start
command_received -> audio_playback_start
```
