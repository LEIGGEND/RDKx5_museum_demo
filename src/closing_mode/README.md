# closing_mode

`closing_mode` is a ROS2 package that runs a museum closing routine on the
Tarkbot/OpenCTR chassis. It drives to a scan point, rotates in place to look
for people, and plays a closing warning when a person is found during the scan.

## Workflow

```
STARTING
  -> police light turns on
  -> enter APPROACH_FORWARD (0.5 m at 0.10 m/s, detection ignored)
  -> enter SCAN_360 (360 deg in place, detection armed)
  -> enter FINAL_FORWARD (0.5 m at 0.10 m/s)
  -> enter COOLDOWN (5 s wait, detector ignored)
  -> IDLE
```

During `SCAN_360`, if a person is detected for at least `person_hold_sec`, the
routine transitions to `SCAN_WARNING`:

1. Stop the chassis.
2. Sound the buzzer for 3 seconds.
3. Publish `时间到了请离开场馆` on `/tts_text`.
4. Ignore detections for 1 second.
5. Skip the remaining scan and continue with the final 0.5 m forward segment.

The detector is disarmed during normal driving and armed only during `SCAN_360`.
This flow does not launch `person_follower`.

## Files

```
src/closing_mode/
  package.xml
  setup.py
  setup.cfg
  resource/closing_mode
  closing_mode/
    __init__.py
    state_machine.py      # pure-Python state machine, no ROS dependency
    chassis_serial.py     # OpenCTR/Tarkbot X-Protocol helpers
    tts.py                # closing announcement publisher helper
    closing_mode_node.py  # ROS2 node
  config/
    closing_mode.yaml
  launch/
    closing_mode.launch.py
```

## Build

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select closing_mode
source install/setup.bash
```

## Run

```bash
cd /root/robot_ws
source envs.sh
ros2 run closing_mode closing_mode_node
```

Or via launch:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch closing_mode closing_mode.launch.py
```

Launch arguments:

- `config_file` (default `install/closing_mode/share/closing_mode/config/closing_mode.yaml`)
- `serial_port` (default `/dev/ttyACM0`)
- `enable_drive` (default `true`)

Node CLI flags:

- `--serial-port SERIAL_PORT`
- `--serial-baudrate SERIAL_BAUD_RATE` (default 230400)
- `--detection-topic DETECTION_TOPIC` (default `/hobot_mono2d_body_detection`)
- `--state-topic STATE_TOPIC` (default `/closing_mode/state`)
- `--progress-topic PROGRESS_TOPIC` (default `/closing_mode/route_progress`)
- `--tts-topic TTS_TOPIC` (default `/tts_text`)

## ROS topics

- Subscribes: `/hobot_mono2d_body_detection` (`ai_msgs/msg/PerceptionTargets`)
- Publishes: `/closing_mode/state` (`std_msgs/msg/String`)
- Publishes: `/closing_mode/route_progress` (`std_msgs/msg/Float32`)
- Publishes: `/tts_text` (`std_msgs/msg/String`)

## Configuration

Key parameters in `config/closing_mode.yaml`:

```yaml
closing_mode_node:
  ros__parameters:
    serial_port: /dev/ttyACM0
    serial_baudrate: 230400
    route_forward_distance_m: 0.5
    route_turn_degrees: 360.0
    route_final_forward_distance_m: 0.5
    route_linear_speed_m_s: 0.10
    route_angular_speed_rad_s: 0.5
    person_hold_sec: 0.6
    warning_buzzer_sec: 3.0
    warning_retrigger_suppress_sec: 1.0
    cooldown_sec: 5.0
    announcement_text: '时间到了请离开场馆'
    police_mode_id: 4
    enable_drive: true
```

## Touch panel integration

`robot_touch_panel` adds a `清馆模式` page with two large buttons:

- `启动清馆`: launches `closing_mode.launch.py`.
- `停止清馆`: stops the closing mode process and any leftover follower.

The page also shows the current state and route progress. The bottom
`急停/停止` button also cancels the closing mode, stops the follower,
turns the buzzer off, and sends a zero-speed frame.

## Safety

- The chassis must be on a clear rail before pressing `Start`.
- `Stop` cancels the routine immediately, sends zero speed, and turns the
  police light off.
- The routine is single shot; re-running requires a fresh `Start` press
  after the cooldown.
- The detector is disarmed during normal driving and armed only during the
  360 degree scan.
- The closing mode and the touch panel share the STM32 serial port, so
  direct serial tools should not run concurrently with `tarkbot_robot`
  unless intentional.

## Verification

- `python3 -m py_compile` for all new Python files: passed.
- `colcon build --packages-select closing_mode`: passed.
- `ros2 pkg prefix closing_mode` and `ros2 pkg executables closing_mode`:
  passed.
- `ros2 launch closing_mode closing_mode.launch.py --show-args`: passed.
- `ros2 run closing_mode closing_mode_node --help`: passed.
- Full route state machine smoke test: expected sequence is
  `STARTING -> APPROACH_FORWARD -> SCAN_360 -> FINAL_FORWARD -> COOLDOWN -> IDLE`.
- Scan warning smoke test: expected sequence is
  `SCAN_360 -> SCAN_WARNING -> WARNING_COOLDOWN -> FINAL_FORWARD` with one
  3-second buzzer and one `/tts_text` publication.
