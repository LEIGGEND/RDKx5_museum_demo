# Closing mode

`closing_mode` drives the museum guide robot to a scan point, rotates in place to look for people, sounds the buzzer, and plays a closing announcement if someone is found during the scan. The routine is started from the touchscreen control panel.

## State machine

```
IDLE -> STARTING -> APPROACH_FORWARD -> SCAN_360 -> FINAL_FORWARD -> COOLDOWN -> IDLE
```

`APPROACH_FORWARD` drives 0.5 m with detection ignored. `SCAN_360` rotates 360 degrees with detection armed. `FINAL_FORWARD` drives the last 0.5 m after the scan.

During `SCAN_360`, if a person is detected for at least `person_hold_sec`, the routine transitions to `SCAN_WARNING`:

1. Stop motion.
2. Buzz the buzzer for 3 seconds.
3. Publish `时间到了请离开场馆` on `/tts_text`.
4. Ignore detections for 1 second in `WARNING_COOLDOWN`.
5. Skip the remaining scan and continue with `FINAL_FORWARD`.

The detector is armed only during `SCAN_360`. Normal forward driving and final cooldown ignore detections, and this flow does not start `person_follower`.

After `COOLDOWN` finishes, the routine re-enters `IDLE` and can be re-triggered from the touch panel.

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

The launch file accepts the same arguments as the touch panel uses:

```bash
ros2 launch closing_mode closing_mode.launch.py serial_port:=/dev/ttyACM0 enable_drive:=true
```

## Touch panel integration

The `robot_touch_panel` package adds a `closing_mode` page with `Start` and `Stop` buttons, the current state, and a route progress bar. Other pages (`灯光模式`, `蜂鸣器`, `人体跟随`, `底盘调试`) are locked while the routine is running.

## Safety

- The chassis must be on a clear rail before pressing `Start`.
- The routine always sends a zero speed frame on `Stop` or on shutdown.
- The light effect switches off when the routine returns to `IDLE`.
- The scan warning flow does not launch `person_follower`, so `/cmd_vel` remains outside this routine.
