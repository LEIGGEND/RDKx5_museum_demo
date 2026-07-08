# HDMI display recovery

This robot currently uses `lightdm` + `Xorg :0` and starts the touchscreen / kiosk clients once at session startup. When HDMI drops and comes back, the kernel sees the connector again, but nothing in the current stack automatically reapplies the X11 mode.

## Symptoms

- HDMI screen goes black after a cable bump or monitor power cycle.
- The robot itself keeps running.
- Rebooting restores the picture because it recreates the X session.

## Root cause

- `lightdm` and `Xorg :0` stay alive after the HDMI link blips.
- The running GUI clients (`robot_touch_panel`, Chromium kiosk, RViz wrappers) only connect to `DISPLAY=:0` once when they start.
- There was no existing udev, systemd path, or XRandR watcher that ran `xrandr --output HDMI-1 --auto` after reconnect.

## Manual recovery without reboot

```bash
cd /root/robot_ws
source envs.sh
robot_display_status
robot_display_recover
```

`robot_display_recover` waits briefly for the connector to settle, then runs:

```bash
DISPLAY=:0 XAUTHORITY=<detected> xrandr --output HDMI-1 --off
DISPLAY=:0 XAUTHORITY=<detected> xrandr --output HDMI-1 --auto --primary
DISPLAY=:0 XAUTHORITY=<detected> xset dpms force on
DISPLAY=:0 XAUTHORITY=<detected> xset s reset
```

If the GUI session itself is wedged and `robot_display_recover` does not restore the picture, use the heavier fallback below. This restarts the display manager only; it does **not** reboot the robot:

```bash
cd /root/robot_ws
source envs.sh
robot_display_recover_hard
```

`robot_display_recover_hard` also waits for the `sunrise` X session to come back and relaunches `robot_touch_panel` if it is not already running.

or run the restart step by itself:

```bash
cd /root/robot_ws
source envs.sh
robot_display_restart_lightdm
```

## Install automatic hotplug recovery

```bash
cd /root/robot_ws
source envs.sh
sudo robot_display_install_service
```

That installs and enables:

- `/etc/systemd/system/robot-hdmi-recover.service`
- `/etc/systemd/system/robot-hdmi-recover.path`

The `path` unit watches `/sys/class/drm/card0-HDMI-A-1/status` and triggers the recovery helper when the file changes.

To make future `lightdm` restarts bring the panel back automatically at login, reinstall the launcher so it is copied to both the desktop launcher directory and XFCE autostart:

```bash
/root/robot_ws/src/robot_touch_panel/scripts/install_desktop_launcher.sh
```

## Inspect current state

```bash
cd /root/robot_ws
source envs.sh
robot_display_status
```

The status command reports:

- `lightdm` state
- all `/sys/class/drm/*/status` connector states
- detected Xauthority file
- `xrandr --query`
- running touch-panel / Chromium kiosk processes
- whether the hotplug watcher is enabled

## Notes

- The helper assumes the active HDMI output is `HDMI-1` backed by `/sys/class/drm/card0-HDMI-A-1/status`, which matches the current robot image.
- If the connector name changes on a future image, override it temporarily with `ROBOT_DISPLAY_CONNECTOR=<name> robot_display_recover` or update the systemd unit template before reinstalling.
- The helper intentionally tries `xrandr` first because it restores the picture without tearing down the whole X session.
