# OriginBot SLAM Runbook

This project restores the OriginBot 2D LiDAR SLAM flow for the museum guide robot using the current `/root/robot_ws` workspace.

## Package Layout

The restored package is:

```text
/root/robot_ws/src/originbot_navigation
```

The current robot base driver is:

```text
/root/robot_ws/src/tarkbot_robot
```

## Expected Runtime Topics

The SLAM stack expects:

```text
/odom    nav_msgs/Odometry from tarkbot_robot
/imu     sensor_msgs/Imu from tarkbot_robot, optional for EKF
/scan    sensor_msgs/LaserScan from vp100_ros2 on this robot
/cmd_vel geometry_msgs/Twist consumed by tarkbot_robot
/tf      odom -> base_footprint and base_footprint -> laser_link
```

## Expected TF Tree

```text
map
  -> odom
      -> base_footprint
          -> laser_link
          -> base_link
              -> camera_link
```

Cartographer publishes `map -> odom`. The robot base publishes `odom -> base_footprint`. The current SLAM launch publishes `base_footprint -> laser_link` as a static transform so the LiDAR is directly attached to the frame tracked by Cartographer.

## Build

Always load the project environment first:

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select originbot_navigation
```

## SLAM Launch

The current project-specific launch for this robot is:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch originbot_navigation vp100_slam.launch.py
```

For a single-command mapping session that starts SLAM, RViz, and keyboard control together:

```bash
cd /root/robot_ws
source envs.sh
./scripts/start_originbot_mapping.sh
```

If a previous mapping session did not exit cleanly, stop all mapping-related processes first:

```bash
cd /root/robot_ws
source envs.sh
./scripts/stop_originbot_mapping.sh
```

This script starts `vp100_slam.launch.py` in the background, opens RViz through the configured desktop session, and keeps `WASD` teleop in the current terminal. Press `q` or `Ctrl-C` in the teleop terminal to save the current map and then stop the SLAM stack.

At startup the script also runs `iw dev wlan0 set power_save off` when `iw` is available. This reduces Wi-Fi latency spikes, but it does not prevent campus-network roaming between APs. If SSH still drops while the robot is moving, prefer a dedicated hotspot or a fixed nearby AP instead of `NJU-WLAN` roaming.

`start_originbot_mapping.sh` now enforces a single active mapping session. This follows the official OriginBot SLAM guide more closely: one base + one lidar + one Cartographer instance at a time. Stacking multiple `vp100_slam` launches at once corrupts `/scan`, `/odom`, and the resulting map.

It starts:

```text
tarkbot_robot
vp100_ros2
base_footprint -> laser_link static TF
cartographer_node
cartographer_occupancy_grid_node
```

To start RViz with the preconfigured map/scan/TF view in the same launch:

```bash
cd /root/robot_ws
source envs.sh
export DISPLAY=:0
export XAUTHORITY=/home/sunrise/.Xauthority
ros2 launch originbot_navigation vp100_slam.launch.py start_rviz:=true
```

If you prefer to keep RViz in a separate GUI terminal, run:

```bash
sudo -u sunrise bash -lc 'export DISPLAY=:0; export XAUTHORITY=/home/sunrise/.Xauthority; cd /root/robot_ws; source envs.sh; rviz2 -d /root/robot_ws/install/originbot_navigation/share/originbot_navigation/config/vp100_slam.rviz'
```

## Keyboard Control

The custom teleop script is:

```bash
cd /root/robot_ws
source envs.sh
python3 scripts/wasd_teleop.py
```

Key mapping:

```text
w  forward
a  turn left
s  backward
d  turn right
u  faster
j  slower
space or k  stop
q  quit
```

By default, `./scripts/start_originbot_mapping.sh` saves the map on exit to:

```text
/root/robot_ws/src/originbot_navigation/maps/museum_map.yaml
/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm
```

The startup script waits `1.5s` after teleop exit before saving so Cartographer can publish the last settled map update.

You can override the save target for a run with:

```bash
MAP_NAME=museum_map_2 ./scripts/start_originbot_mapping.sh
```

If the robot base or LiDAR are already running, disable those pieces:

```bash
ros2 launch originbot_navigation vp100_slam.launch.py start_robot:=false
```

```bash
ros2 launch originbot_navigation vp100_slam.launch.py start_lidar:=false
```

The generic `ydlidar_ros2_driver` was tested against the connected device and could open `/dev/ttyUSB0`, but failed to parse valid scan frames. The OriginBot `vp100_ros2` driver successfully published `/scan` from the same serial device, so use VP100 for this robot.

The bundled RViz config uses:

```text
Fixed Frame: map
Map topic: /map
LaserScan topic: /scan
TF enabled
```

If `Map` shows `Warning`, first verify the transform chain and topic flow with:

```bash
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo base_footprint laser_link
```

## Map Saving

After mapping, save from the current directory:

```bash
ros2 run nav2_map_server map_saver_cli -f museum_map --ros-args -p save_map_timeout:=10000.0
```

Place the saved files here for the default navigation launch:

```text
/root/robot_ws/src/originbot_navigation/maps/museum_map.yaml
/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm
```

Rebuild after adding the map if not using symlink install:

```bash
colcon build --packages-select originbot_navigation
```

## Navigation Launch

After `nav2_bringup` is available and a map exists:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch originbot_navigation nav_bringup.launch.py map:=/root/robot_ws/src/originbot_navigation/maps/museum_map.yaml
```

For a one-command localization/navigation session that starts the base, lidar, Nav2, and RViz together:

```bash
cd /root/robot_ws
source envs.sh
./scripts/start_originbot_navigation.sh
```

This script launches `vp100_nav.launch.py` in the background, loads the saved map, starts RViz, and leaves the terminal free. The launch is started with `nohup`, so it survives a normal SSH disconnect better than a foreground session.

Current hardware note: the VP100 lidar is expected on `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` instead of relying on the less stable `/dev/ttyUSB0` name.

Navigation preflight in RViz:

```text
1. Confirm /scan is visible and the TF tree is stable.
2. Use 2D Pose Estimate near the robot's real pose.
3. Wait for AMCL to settle before sending the first goal.
4. Use 2D Goal Pose to navigate.
```

If the log shows `AMCL cannot publish a pose or update the transform. Please set the initial pose...`, the lidar and odometry may already be healthy. In that state, confirm `/scan` is updating, then use `2D Pose Estimate` so AMCL can begin publishing `map -> odom` and `/amcl_pose`.

If `/scan` is missing, first inspect the lidar device path:

```bash
ls -l /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
```

If a previous navigation session is still running, stop it first:

```bash
cd /root/robot_ws
source envs.sh
./scripts/stop_originbot_navigation.sh
```

Override the map file for a run with:

```bash
MAP_PATH=/root/robot_ws/src/originbot_navigation/maps/museum_map.yaml ./scripts/start_originbot_navigation.sh
```

### Optional moving-obstacle safety layer

The navigation stack now supports an optional `nav2_collision_monitor`
scan-based safety layer. It is **disabled by default** so existing
behavior is unchanged unless the operator explicitly opts in.

Enable it for a run with:

```bash
cd /root/robot_ws
source envs.sh
ENABLE_COLLISION_MONITOR=1 START_RVIZ=0 ./scripts/start_originbot_navigation.sh
```

Override the monitor params file if you need a temporary tuning file:

```bash
cd /root/robot_ws
source envs.sh
ENABLE_COLLISION_MONITOR=1 \
COLLISION_MONITOR_PARAMS_FILE=/root/robot_ws/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml \
./scripts/start_originbot_navigation.sh
```

The default package-local params file is:

```text
/root/robot_ws/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml
```

It defines two forward zones on `/scan`:

- `PolygonStop`: hard stop near the robot front.
- `PolygonSlow`: slowdown zone farther ahead.

When collision monitoring is enabled, the current `NavigateToPose` behavior tree
also switches from the upstream default tree to the project-local override at:

```text
/root/robot_ws/src/originbot_navigation/behavior_trees/navigate_to_pose_backoff_resume.xml
```

This override keeps Nav2's normal rerouting behavior, but when the path becomes
significantly longer near the goal it:

```text
CancelControl -> Wait(1s) -> retry FollowPath
```

and if the navigation subtree still fails it escalates to the system recovery
round-robin with:

```text
Clear costmaps -> BackUp(0.30m @ 0.05m/s) -> Spin -> Wait(5s)
```

So the effective live behavior is:

```text
reroute when possible -> slow/stop on near-field scan safety zones ->
back away and retry the same goal if the BT deems the path persistently blocked
```

### Stationary-first validation

Per the current project safety workflow, first validate the new safety
layer **without sending motion goals**:

```bash
cd /root/robot_ws
source envs.sh
ENABLE_COLLISION_MONITOR=1 START_RVIZ=0 ./scripts/start_originbot_navigation.sh
ros2 lifecycle get /collision_monitor
ros2 topic echo /scan --once
```

Expected stationary checks:

```text
- /collision_monitor reaches active [3]
- /scan is present and updating
- navigation.log stays free of launch-time exceptions
```

Only after the stationary checks pass should the operator proceed to a
supervised low-speed motion test.

### Low-speed motion validation for backoff-and-resume

After `2D Pose Estimate` has produced `/amcl_pose` and `map -> odom`, use RViz
`2D Goal Pose` and observe these expected phases:

```text
1. Empty path: robot drives directly to goal.
2. Obstacle near path but not in stop zone: Nav2 reroutes around it.
3. Obstacle enters PolygonSlow: /cmd_vel is reduced while cmd_vel_nav continues.
4. Obstacle persistently blocks the path: BT may cancel control, wait briefly,
   then invoke BackUp before retrying the same goal.
```

Useful live checks:

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /cmd_vel_nav
ros2 topic echo /cmd_vel
ros2 topic echo /polygon_slowdown --once
ros2 topic echo /polygon_stop --once
```

Interpretation:

```text
- cmd_vel_nav changes but cmd_vel is scaled down -> collision_monitor slowdown
- cmd_vel_nav changes but cmd_vel goes to zero -> collision_monitor stop
- planner/controller keep issuing new path updates and the robot steers around -> Nav2 rerouting
- goal pauses, robot backs up, then continues to the same target -> BT backoff-and-resume path
```

## Runtime Dependencies

As of 2026-06-06, these dependencies have been restored:

```text
cartographer_ros: /opt/ros/humble
nav2_bringup: /opt/ros/humble
robot_localization: /opt/ros/humble
ydlidar_ros2_driver: /root/robot_ws/install/ydlidar_ros2_driver
YDLidar-SDK: /usr/local
vp100_ros2: /root/robot_ws/install/vp100_ros2
```

The YDLidar ROS2 driver source is in:

```text
/root/robot_ws/src/ydlidar_ros2_driver
```

The upstream driver was patched for ROS2 Humble parameter declaration compatibility.

The working OriginBot VP100 driver source is in:

```text
/root/robot_ws/src/vp100_ros2
```
