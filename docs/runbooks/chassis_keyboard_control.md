# Chassis keyboard control

This tool sends OpenCTR/Tarkbot X-Protocol frames directly over the STM32 serial port. It does not depend on ROS.

Tool path:

```text
/root/robot_ws/scripts_py/chassis_keyboard_control.py
```

Install dependency if needed:

```bash
python3 -m pip install pyserial
```

Default USB serial port:

```bash
cd /root/robot_ws
python3 scripts_py/chassis_keyboard_control.py --port /dev/ttyACM0
```

TTL serial port:

```bash
cd /root/robot_ws
python3 scripts_py/chassis_keyboard_control.py --port /dev/ttyTHS1
```

Allow motion control:

```bash
cd /root/robot_ws
python3 scripts_py/chassis_keyboard_control.py --port /dev/ttyACM0 --enable-drive
```

If `--port` is omitted, the tool tries `/dev/ttyACM0`, then `/dev/ttyTHS1`, then `/dev/ttyUSB0`.

Safety:

- Do not run this while `tarkbot_robot` owns `/dev/tarkbot_base` unless you are intentionally bypassing the ROS base driver.
- Motion keys are disabled unless `--enable-drive` is passed.
- On exit, the tool sends buzzer off and a zero-speed frame, then closes the serial port.

Keys:

```text
1..6    switch RGB mode
c       next color preset
C       previous color preset
]       brightness up
[       brightness down
z       light off
f       save current light effect to EEPROM
m       buzzer on/off
n       short beep
N       double beep
M       long beep
0       demo: next mode + next color
i       IMU calibration
t       model check
h       help
q       quit
```

With `--enable-drive`:

```text
w       forward speed +0.1 m/s
s       backward speed -0.1 m/s
a       left angular speed +0.3 rad/s
d       right angular speed -0.3 rad/s
x       stop motion
```

Acceptance checks:

- Press `n`: short buzzer beep.
- Press `1`: RGB strip enters solid mode.
- Press `c`: RGB color changes.
- Press `]` and `[`: brightness changes.
- Press `4`: RGB strip enters police mode.
- Press `z`: RGB strip turns off.
- Press `f`: current effect is saved.
- Without `--enable-drive`, press `w`: warning only, no speed frame.
- With `--enable-drive`, `w/s/a/d/x` send speed frames and exit sends zero speed.
