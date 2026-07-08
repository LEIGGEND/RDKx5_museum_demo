# person_follower

`person_follower` 是一个 ROS2 人体跟随控制节点，用于把人体检测结果转换成小车速度控制指令。

## 功能链路

```text
/hobot_mono2d_body_detection
  ↓
person_follower
  ↓
/cmd_vel
```

节点订阅人体检测结果，从检测框中选择最大的人体/身体 ROI，然后根据目标在画面中的位置和大小发布 `geometry_msgs/msg/Twist`。固件更新后推荐使用本包的 USB 检测兼容 launch，不再依赖旧的 `originbot_bringup camera_websoket_display.launch.py`。

## 订阅与发布

订阅：

```text
/hobot_mono2d_body_detection
ai_msgs/msg/PerceptionTargets
```

发布：

```text
/cmd_vel
geometry_msgs/msg/Twist
```

## 控制逻辑

节点会筛选满足条件的 ROI：

```text
target.type 或 roi.type 包含 person / body / 人体
confidence >= min_confidence
```

控制规则：

- 选择面积最大的人体框作为跟随目标。
- 人体框中心偏左/偏右时，控制 `angular.z` 转向。
- 人体框高度过小，认为目标偏远，控制 `linear.x` 前进。
- 人体框高度过大，认为目标偏近，控制 `linear.x` 后退。
- 没有检测到人体，或者检测结果超时，发布 0 速度停车。
- 节点退出时发布 0 速度停车。

## 主要文件

```text
/root/robot_ws/src/person_follower/person_follower/person_follower_node.py
/root/robot_ws/src/person_follower/config/person_follower.yaml
/root/robot_ws/src/person_follower/launch/person_follower.launch.py
/root/robot_ws/src/person_follower/launch/person_follower_usb_detection.launch.py
/root/robot_ws/src/person_follower/launch/person_follower_raw_image_detection.launch.py
```

## 构建

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select person_follower
source install/setup.bash
```

验证包是否可用：

```bash
ros2 pkg prefix person_follower
ros2 pkg executables person_follower
ros2 launch person_follower person_follower.launch.py --show-args
```

期望看到：

```text
person_follower -> /root/robot_ws/install/person_follower
person_follower person_follower
```

## 运行

先加载工作空间环境：

```bash
cd /root/robot_ws
source envs.sh
```

如果人体检测还没有启动，推荐直接启动本包的 USB 检测兼容链路和跟随控制器：

```bash
ros2 launch person_follower person_follower_usb_detection.launch.py
```

默认 USB 设备是 `/dev/video0`，如果摄像头在其他设备上：

```bash
ros2 launch person_follower person_follower_usb_detection.launch.py usb_video_device:=/dev/video8
```

如果已经有相机节点发布 `/image`，不要重复启动相机：

```bash
ros2 topic info /image
```

如果 `/image` 是 `sensor_msgs/msg/Image`，使用 raw image 兼容链路：

```bash
ros2 launch person_follower person_follower_raw_image_detection.launch.py
```

如果 `/image` 是压缩 JPEG 图像，复用现有相机并启动解码、检测和跟随：

```bash
ros2 launch person_follower person_follower_usb_detection.launch.py start_camera:=false
```

如果外部已经发布 `/hobot_mono2d_body_detection`，只启动人体跟随：

```bash
cd /root/robot_ws
source envs.sh
ros2 launch person_follower person_follower.launch.py
```

也可以使用 `envs.sh` 中的函数：

```bash
robot_run_person_follower
```

观察人体检测输入：

```bash
ros2 topic echo /hobot_mono2d_body_detection
```

观察速度输出：

```bash
ros2 topic echo /cmd_vel
```

## 参数

默认参数文件：

```text
/root/robot_ws/src/person_follower/config/person_follower.yaml
```

关键参数：

```yaml
detection_topic: /hobot_mono2d_body_detection
cmd_vel_topic: /cmd_vel
image_width: 800.0
image_height: 600.0
target_height_ratio: 0.75
deadband_x_ratio: 0.06
deadband_height_ratio: 0.05
linear_kp: 0.7
angular_kp: 1.2
max_linear_speed: 0.25
max_angular_speed: 0.8
min_confidence: 0.0
target_timeout_sec: 0.6
control_rate_hz: 10.0
```

调参建议：

- 车速太快：降低 `max_linear_speed`。
- 转向太猛：降低 `angular_kp`。
- 希望离人远一点：降低 `target_height_ratio`。
- 希望跟得近一点：提高 `target_height_ratio`。
- 检测不稳定导致频繁停车：适当提高 `target_timeout_sec`。
- 如果摄像头分辨率不是 800x600，修改 `image_width` / `image_height`，或通过 `person_follower_usb_detection.launch.py image_width:=... image_height:=...` 覆盖。
- 第一次实车测试建议先把 `max_linear_speed` 调到 `0.10` 左右。

## 已完成验证

已经通过以下验证：

```bash
python3 -m py_compile /root/robot_ws/src/person_follower/person_follower/person_follower_node.py /root/robot_ws/src/person_follower/launch/person_follower_usb_detection.launch.py /root/robot_ws/src/person_follower/launch/person_follower_raw_image_detection.launch.py
colcon build --packages-select person_follower
ros2 pkg prefix person_follower
ros2 pkg executables person_follower
ros2 launch person_follower person_follower.launch.py --show-args
ros2 launch person_follower person_follower_usb_detection.launch.py --show-args
ros2 launch person_follower person_follower_raw_image_detection.launch.py --show-args
```

还做过一次模拟 `target.type` 为空、`roi.type=body` 的 Python 烟雾测试，确认节点可以解析新版检测框；并用隔离 `ROS_DOMAIN_ID=229` 短启动 `person_follower_raw_image_detection.launch.py`，确认检测节点能加载绝对模型并订阅 `/image`。

## 注意事项

- 当前已经完成代码、构建和模拟消息验证。
- 尚未完成实车摄像头检测和底盘运动测试。
- 第一次实车运行时建议架空车轮，或者把最大速度调低后再测试。
- 如果 `/hobot_mono2d_body_detection` 没有输出，`person_follower` 会保持停车状态。
