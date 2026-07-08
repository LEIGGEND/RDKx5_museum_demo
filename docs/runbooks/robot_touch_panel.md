# Robot touch panel

`robot_touch_panel` is a touchscreen GUI package for the museum guide robot. It provides large mode buttons for guide control, museum annotation, LiDAR mapping, person following, RGB lights, buzzer, closing mode, voice playback, network camera display, and chassis debug commands.

## Build

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select robot_touch_panel
source install/setup.bash
```

## Run From Terminal

From the RDK X5 desktop terminal:

```bash
cd /root/robot_ws
source envs.sh
ros2 run robot_touch_panel touch_panel
```

From a root SSH shell without `DISPLAY`, use the wrapper:

```bash
/root/robot_ws/src/robot_touch_panel/scripts/start_touch_panel.sh
```

Or set the desktop display explicitly:

```bash
cd /root/robot_ws
source envs.sh
DISPLAY=:0 XAUTHORITY=/home/sunrise/.Xauthority ros2 run robot_touch_panel touch_panel
```

Fullscreen:

```bash
ros2 run robot_touch_panel touch_panel --fullscreen
```

Use a specific STM32 serial port:

```bash
ros2 run robot_touch_panel touch_panel --port /dev/ttyACM0
```

## Desktop Icon

The desktop launcher uses this icon:

```text
/root/robot_ws/src/robot_touch_panel/assets/robot_touch_panel.svg
```

Install the desktop launcher for the current desktop user:

```bash
/root/robot_ws/src/robot_touch_panel/scripts/install_desktop_launcher.sh
```

When run as root on this robot, the installer targets `/home/sunrise/.local/share/applications` and `/home/sunrise/.config/autostart` by default. Override with `TOUCH_PANEL_DESKTOP_HOME=/path/to/home` if needed.

Then open `机器人控制面板` from the Ubuntu desktop. The launcher runs:

```bash
/root/robot_ws/src/robot_touch_panel/scripts/start_touch_panel.sh
```

页眉电池状态右侧提供 `暂停刷新` / `恢复刷新` 按钮：

- `暂停刷新`：暂停电池、调试状态、声音活动这类周期性 UI 刷新，方便在触摸屏上顺畅滑动、切页、点选模块。
- `恢复刷新`：恢复这些周期刷新。
- 这个开关不会禁用你手动点击的功能按钮；例如进入 `导航模式` 后，仍然可以手动点 `刷新导航状态`。

## Debug Desktop Button Connectivity

When a desktop button appears to do nothing, first run the same package from a terminal so stderr is visible:

```bash
cd /root/robot_ws
source envs.sh
DISPLAY=:0 XAUTHORITY=/home/sunrise/.Xauthority ros2 run robot_touch_panel touch_panel
```

For the `清馆模式` button, verify the target package is discoverable before opening the panel:

```bash
cd /root/robot_ws
source envs.sh
ros2 pkg prefix closing_mode
ros2 pkg executables closing_mode
ros2 launch closing_mode closing_mode.launch.py --show-args
```

Use `启动环境` on the `清馆模式` page to one-click start both prerequisites for person detection and spoken warnings:

```bash
tail -n 80 /tmp/robot_touch_panel_network_camera.log
tail -n 80 /tmp/robot_touch_panel_matcha_tts.log
```

After pressing `启动清馆`, inspect the subprocess log captured by the panel:

```bash
tail -n 80 /tmp/robot_touch_panel_closing_mode.log
```

The button starts `closing_mode.launch.py`, waits for `/closing_mode_node/start`, and then calls the Trigger service. To isolate the ROS side without the UI, launch and trigger it manually:

Before launching `closing_mode`, the panel closes its own STM32 serial connection so `closing_mode_node` can own `/dev/ttyACM0`. If the robot does not move after `启动清馆`, check for another serial owner:

```bash
fuser -v /dev/ttyACM0 /dev/tarkbot_base 2>&1 || true
```

The current scan-warning flow still expects camera and TTS to be running first, but the `清馆模式` page now provides `启动环境` and `关闭环境` buttons that start or stop both `网络摄像` and `打开语音` together.

The panel also clears stale `closing_mode.launch.py` and `closing_mode_node` processes before starting a new run. This avoids intermittent ROS context errors when a previous清馆 process did not fully exit before the next click.

```bash
cd /root/robot_ws
source envs.sh
ros2 launch closing_mode closing_mode.launch.py
```

In a second terminal:

```bash
cd /root/robot_ws
source envs.sh
ros2 service list | grep /closing_mode_node/start
ros2 service call /closing_mode_node/start std_srvs/srv/Trigger '{}'
ros2 service call /closing_mode_node/stop std_srvs/srv/Trigger '{}'
```

If the log says the package, executable, or launch file is missing, rebuild and source the workspace in the same shell before retrying:

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select closing_mode robot_touch_panel
source install/setup.bash
```

Use the same pattern for any new feature package wired to a button: confirm `ros2 pkg prefix <package>`, confirm `ros2 pkg executables <package>`, smoke-test `ros2 launch <package> <file.launch.py> --show-args`, then click the desktop button and read the matching `/tmp/robot_touch_panel_<feature>.log` file.

## 展品导航模块

`导航模式` 页现在提供完整的展品导航按键流；`讲解模式` 保留讲解前端/后端控制，并把“开始讲解”改为到达后的业务命令：

- `讲解模式` -> `打开讲解前端`：只打开 Chromium kiosk，不代表开始讲解。
- `讲解模式` -> `开始讲解`：读取 `/museum_guide/device_state`，只有 `state=ARRIVED` 且 `can_start_speaking=true` 时，才向 `/museum_guide/start_speaking` 发布 `current_exhibit`。当前 demo YAML 已改为到达后自动讲解，所以这个按钮主要作为手动兜底保留。
- `讲解模式` 当前没有面板侧的 `不要` 或 `退出讲解` 按钮；这些是 kiosk 页面里的业务按钮。
- `刷新讲解状态`：显示当前 `IDLE/MOVING/ARRIVED/SPEAKING`、展品、是否可开始讲解、到达确认状态。
- `museum_pointing_selector` 现在只在设备状态为 `ARRIVED` 或 `SPEAKING` 时向 `/sign` 转发稳定指向结果。
- `museum_guide` 现在在 `MOVING` 时完全阻断 ASR；语音导航、语音问答都不会在移动中被接受。

- `一键准备 Mock 导航`：启动 `museum_navigation_manager` 的 mock 执行器并刷新状态。
- `一键准备 Nav2 导航`：先运行 `./scripts/start_originbot_navigation.sh`，再启动 `museum_navigation_manager` 的 nav2 执行器。
- `1 · 越王勾践剑`、`2 · 三星堆金面铜人像`、`3 · 后母戊鼎`：直接向 `/museum_navigation/go_to_exhibit` 下发 `exhibit_001/002/003` 请求。
- 仍保留 `启动导航管理(Mock)`、`启动导航管理(Nav2)`、`启动导航底座(避障关)`、`启动导航底座(避障开)`、`开始展品巡航`、`取消导航`、`刷新导航状态` 这些细粒度按钮，方便分步调试。

避障相关按钮约定：

- `启动导航底座(避障关)`：显式以 `ENABLE_COLLISION_MONITOR=0` 启动导航底座。
- `启动导航底座(避障开)`：显式以 `ENABLE_COLLISION_MONITOR=1` 启动导航底座，并接入 `dynamic_obstacle_avoidance` 包。
- 页面中的 `避障模式:` 标签会同步显示当前按钮选择的模式。

推荐实机流程：

```bash
1. 打开面板 → 进入“导航模式”
2. 点击“一键准备 Nav2 导航”
3. 确认状态栏出现“Nav2 导航流程已准备”
4. 直接点击 `1` / `2` / `3` 展品按钮
5. 用“刷新导航状态”观察 `/museum_navigation/status_summary`
```

如需在触摸屏上显式开启停车兜底层，改用下面流程：

```text
1. 打开面板 → 进入“导航模式”
2. 点击“启动导航底座(避障开)”
3. 再点击“启动导航管理(Nav2)”
4. 观察 `避障模式: 已启用`
5. 用“刷新导航状态”确认导航侧正常，再开始实机验证
```

推荐无运动调试流程：

```bash
1. 打开面板 → 进入“导航模式”
2. 点击“一键准备 Mock 导航”
3. 直接点击 `1` / `2` / `3` 展品按钮
4. 用“模拟到达” / “模拟失败”验证完整状态流
```

For the `展品标注` page, verify the GUI package before opening the panel:

```bash
cd /root/robot_ws
source envs.sh
ros2 pkg executables museum_pointing_selector_gui
ros2 run museum_pointing_selector_gui museum_annotator_gui --help
```

The page runs:

```bash
cd /root/robot_ws
source envs.sh
DISPLAY=:0 XAUTHORITY=/home/sunrise/.Xauthority ros2 run museum_pointing_selector_gui museum_annotator_gui
```

Inspect its panel log with:

```bash
tail -n 80 /tmp/robot_touch_panel_museum_annotation.log
```

For the `建图与键盘` page, verify the mapping wrapper and keyboard tools before opening the panel:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch originbot_navigation vp100_slam.launch.py --show-args
python3 scripts/wasd_teleop.py --help
python3 scripts_py/chassis_keyboard_control.py --help
```

The page opens a desktop terminal that runs:

```bash
cd /root/robot_ws
source envs.sh
./scripts/start_originbot_mapping.sh
```

Stopping the mapping button runs:

```bash
cd /root/robot_ws
source envs.sh
./scripts/stop_originbot_mapping.sh
```

The `打开串口键盘` button opens:

```bash
cd /root/robot_ws
python3 scripts_py/chassis_keyboard_control.py --port /dev/ttyACM0
```

Inspect their panel logs with:

```bash
tail -n 80 /tmp/robot_touch_panel_originbot_mapping_terminal.log
tail -n 80 /tmp/robot_touch_panel_chassis_keyboard.log
```

For the `打开语音` page, verify the TTS package and playback device before opening the panel:

```bash
cd /root/robot_ws
source envs.sh
robot_audio_status
ros2 pkg executables matcha_tts
```

The button runs:

```bash
cd /root/robot_ws
source envs.sh
robot_audio_apply
ros2 run matcha_tts matcha_tts --ros-args -p playback_device:=$PLAYBACK_DEVICE
```

After launching the process, the panel waits for `/matcha_tts` to appear in `ros2 node list`. The Matcha ONNX models still take time to load on this robot, so the first cold start can take about 20 to 30 seconds before the node becomes visible.

Inspect its panel log with:

```bash
tail -n 80 /tmp/robot_touch_panel_matcha_tts.log
```

For the `语音识别` page, verify the ASR package and microphone device before opening the panel:

```bash
cd /root/robot_ws
source envs.sh
robot_audio_status
ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py --show-args
```

The page runs:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch sensevoice_ros2 sensevoice_ros2.launch.py micphone_name:=$ASR_DEVICE asr_pub_topic_name:=/asr_text
```

Inspect its panel log with:

```bash
tail -n 80 /tmp/robot_touch_panel_sensevoice_asr.log
```

For the `网络摄像` page, verify the camera, body-detection, codec, and web packages before opening the panel:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch hobot_usb_cam hobot_usb_cam.launch.py --show-args
ros2 launch hobot_codec hobot_codec_decode.launch.py --show-args
ros2 pkg executables mono2d_body_detection
ros2 launch websocket websocket.launch.py --show-args
```

The page starts USB camera capture from `/dev/video0`, decodes `/image` for `mono2d_body_detection`, publishes `/hobot_mono2d_body_detection`, and passes that smart topic to websocket so the web page shows human-recognition overlays. The access URL is shown in the status bar, normally:

```text
http://<robot-ip>:8000
```

Inspect its panel log with:

```bash
tail -n 80 /tmp/robot_touch_panel_network_camera.log
```

## Modes

- Guide mode: start, stop, replay, and volume preset UI. These buttons are current UI hooks for later integration with `museum_guide` and TTS control.
- Museum annotation: opens/closes the standalone `museum_pointing_selector_gui` window on the desktop for semantic-map pose/region editing.
- LiDAR mapping and keyboard: opens a separate terminal for `start_originbot_mapping.sh` (SLAM + RViz + WASD teleop) and a separate terminal for the direct serial keyboard chassis tool.
- Person following: starts/stops `person_follower.launch.py` from the panel. Distance and max-speed sliders are visible as operator presets; synchronize source config before live use.
- Light mode: sends RGB strip commands over STM32 serial. Solid mode includes R/G/B sliders, and all modes use brightness scaling.
- Buzzer mode: sends short, double, long, and on/off buzzer commands over STM32 serial.
- Closing mode: includes `启动环境` / `关闭环境` buttons that one-click manage the camera + human-detection + TTS stack used during clearing.
- Speech recognition: left-nav page with open/close buttons; starts `sensevoice_ros2` with `micphone_name:=$ASR_DEVICE` and publishes recognized text on `/asr_text`.
- Open voice: left-nav page with open/close buttons; starts `matcha_tts` with `playback_device:=$PLAYBACK_DEVICE` after applying the project audio profile.
- Network camera: left-nav page with open/close buttons; starts USB camera, JPEG decode, `mono2d_body_detection`, and websocket on port `8000` with human-recognition overlays.
- Chassis debug: sends IMU calibration, model check, low-speed forward, and stop commands. Low-speed forward is blocked unless the motion permission checkbox is enabled.

## Safety

- The bottom `急停/停止` button stops panel-started person following, speech recognition, voice playback, network camera, turns off the buzzer, and sends a zero-speed chassis frame.
- The bottom `急停/停止` button also closes the panel-started museum annotation window, stops the mapping workflow, and closes the serial keyboard terminal.
- Do not run direct serial functions at the same time as another process that writes `/dev/ttyACM0` unless intentional.
- Low-speed forward requires an explicit checkbox in the chassis debug page.
