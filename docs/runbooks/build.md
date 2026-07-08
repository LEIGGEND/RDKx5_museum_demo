# Build runbook

Load the project environment first:

```bash
cd /root/robot_ws
source envs.sh
```

Build the workspace with isolated layout:

```bash
colcon build
```

Do not use `--merge-install` unless explicitly requested.

Verify package discovery:

```bash
ros2 pkg prefix matcha_tts
ros2 pkg prefix sensevoice_ros2
ros2 pkg prefix hobot_llamacpp
ros2 pkg prefix audio_msg
```

Expected prefixes:

```text
matcha_tts      -> /root/robot_ws/install/matcha_tts
sensevoice_ros2 -> /root/robot_ws/install/sensevoice_ros2
hobot_llamacpp  -> /opt/tros/humble
audio_msg       -> /opt/tros/humble
```

Check install layout:

```bash
cat /root/robot_ws/install/.colcon_install_layout
```

Expected output:

```text
isolated
```
