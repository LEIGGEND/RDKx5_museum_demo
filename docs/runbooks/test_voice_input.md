# Voice input test runbook

Load the project environment:

```bash
cd /root/robot_ws
source envs.sh
```

List audio devices:

```bash
robot_audio_devices
```

Test raw microphone recording:

```bash
arecord -D "$ASR_DEVICE" -f S16_LE -r 16000 -c 1 -d 5 /tmp/test_mic.wav
aplay -D "$PLAYBACK_DEVICE" /tmp/test_mic.wav
```

With the current default hardware mapping, this resolves to the `CF001 E3`
USB mic for input and E3 for playback. A direct E3 check is:

```bash
arecord -D plughw:CARD=E3,DEV=0 -f S16_LE -r 16000 -c 1 -d 5 /tmp/e3_test.wav
aplay -D plughw:CARD=E3,DEV=0 /tmp/e3_test.wav
```

Start ASR in terminal 1:

```bash
robot_test_asr
```

Watch ASR text in terminal 2:

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /asr_text
```

Speak Chinese test phrases such as:

```text
你好
向前走
向左转
向右转
停止运动
```

If ALSA initialization fails, inspect the stable device mapping first:

```bash
robot_audio_status
robot_audio_preflight
robot_audio_devices
```

The project default avoids drifting numeric card indexes by using the
logical ASR device `robot_mic`, which currently resolves to the `E3`
USB microphone through `ROBOT_AUDIO_ASR_CARD_NAME` in
`config/robot_audio.env`. If the real microphone card name changes,
update that mapping instead of switching back to `plughw:0,0`,
`plughw:1,0`, or `plughw:2,0`.

```bash
robot_audio_asr_device robot_mic
robot_audio_resolve_asr
```

Then run `robot_test_asr` again.
