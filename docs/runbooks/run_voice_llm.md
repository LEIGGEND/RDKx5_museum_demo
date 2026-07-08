# Voice LLM runbook

Load the project environment:

```bash
cd /root/robot_ws
source envs.sh
```

Start the full voice LLM chain:

```bash
robot_run_voice_llm
```

Equivalent explicit command:

```bash
ros2 launch hobot_llamacpp llama_llm.launch.py \
  audio_device:="$ASR_DEVICE" \
  llamacpp_gguf_model_file_name:="$QWEN_MODEL"
```

Observe recognized prompt text in another terminal:

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /prompt_text
```

Observe LLM output text:

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /tts_text
```

Expected flow:

```text
microphone -> sensevoice_ros2 -> /prompt_text -> hobot_llamacpp -> /tts_text -> matcha_tts
```

If speech recognition works but the LLM does not respond, verify the model path:

```bash
ls -lh "$QWEN_MODEL"
```

If TTS does not play audio, verify playback devices:

```bash
robot_audio_devices
```
