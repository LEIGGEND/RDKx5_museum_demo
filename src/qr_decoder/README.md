# qr_decoder 二维码识别包

`qr_decoder` 是迁移到 `/root/robot_ws` 工作空间里的二维码识别功能包。

它的职责很单一：

```text
订阅压缩图像
  ↓
识别二维码
  ↓
把二维码原始内容发布出去
```

默认链路：

```text
/image
  ↓
qr_decoder
  ↓
/sign
```

## 功能说明

节点订阅 `sensor_msgs/msg/CompressedImage` 图像消息，使用 OpenCV 解码图像，再使用 zbar 扫描二维码。

识别到二维码后，节点会把二维码中的原始文本发布为：

```text
std_msgs/msg/String
```

默认输出话题是：

```text
/sign
```

注意：当前迁移后的 `qr_decoder` **只负责识别二维码并发布文本**，不负责解释二维码含义，也不直接控制小车运动。

例如识别到二维码内容是：

```text
Front
```

则 `/sign` 会发布：

```yaml
data: Front
```

## 与旧版本相比的修改

原始代码来自：

```text
/root/origincar/qr_decoder
```

迁移到当前工作空间后做了这些调整：

1. 放入标准工作空间位置：

   ```text
   /root/robot_ws/src/qr_decoder
   ```

2. 保留核心能力：

   ```text
   CompressedImage -> OpenCV -> zbar -> /sign
   ```

3. 移除了未实际使用的 `origincar_msg` 依赖。

   旧代码里声明过 `origincar_msg::msg::Sign` publisher，但实际发布的是 `std_msgs/msg/String` 到 `/sign`。迁移后只保留真实使用的 `std_msgs/msg/String`。

4. 输入/输出话题改为参数：

   ```text
   image_topic   默认 /image
   output_topic  默认 /sign
   ```

5. 增加重复发布控制参数：

   ```text
   publish_duplicates 默认 false
   ```

   默认情况下，相同二维码内容不会连续重复发布，避免同一个二维码在摄像头画面中持续存在时刷屏。

6. 新增 launch 文件：

   ```text
   /root/robot_ws/src/qr_decoder/launch/qr_decoder.launch.py
   ```

7. 新增配套测试二维码图片：

   ```text
   /root/robot_ws/src/qr_decoder/assets
   ```

8. 新增运行手册：

   ```text
   /root/robot_ws/docs/runbooks/run_qr_decoder.md
   ```

9. 已更新项目环境脚本：

   ```text
   /root/robot_ws/envs.sh
   ```

   增加了：

   ```bash
   robot_run_qr_decoder
   ```

## 目录结构

```text
/root/robot_ws/src/qr_decoder/
├── assets/
│   ├── manifest.md
│   ├── qr_1_clockwise.png
│   ├── qr_2_counterclockwise.png
│   ├── qr_3_clockwise.png
│   ├── qr_4_counterclockwise.png
│   ├── qr_front.png
│   └── qr_back.png
├── launch/
│   └── qr_decoder.launch.py
├── src/
│   └── qr_decoder.cpp
├── CMakeLists.txt
├── package.xml
└── README.md
```

## 话题

### 订阅

默认：

```text
/image
```

类型：

```text
sensor_msgs/msg/CompressedImage
```

### 发布

默认：

```text
/sign
```

类型：

```text
std_msgs/msg/String
```

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `image_topic` | `/image` | 输入压缩图像话题 |
| `output_topic` | `/sign` | 二维码识别结果发布话题 |
| `publish_duplicates` | `false` | 是否连续发布重复二维码内容 |

查看 launch 参数：

```bash
cd /root/robot_ws
source envs.sh
ros2 launch qr_decoder qr_decoder.launch.py --show-args
```

## 构建

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select qr_decoder
source install/setup.bash
```

验证：

```bash
ros2 pkg prefix qr_decoder
ros2 pkg executables qr_decoder
```

期望输出类似：

```text
/root/robot_ws/install/qr_decoder
qr_decoder qr_decoder
```

## 运行

先加载环境：

```bash
cd /root/robot_ws
source envs.sh
```

启动二维码识别：

```bash
ros2 launch qr_decoder qr_decoder.launch.py
```

或者使用环境脚本里的函数：

```bash
robot_run_qr_decoder
```

另开一个终端观察识别结果：

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /sign
```

如果你的摄像头压缩图像话题不是 `/image`，可以这样指定：

```bash
ros2 launch qr_decoder qr_decoder.launch.py \
  image_topic:=/your_image_topic \
  output_topic:=/sign
```

如果需要同一个二维码连续重复发布：

```bash
ros2 launch qr_decoder qr_decoder.launch.py \
  publish_duplicates:=true
```

## 配套二维码

已经生成了一套测试二维码，位置：

```text
/root/robot_ws/src/qr_decoder/assets
```

| 文件 | 二维码内容 | 说明 |
|---|---|---|
| `qr_1_clockwise.png` | `1` | 兼容旧逻辑：奇数，顺时针 |
| `qr_2_counterclockwise.png` | `2` | 兼容旧逻辑：偶数，逆时针 |
| `qr_3_clockwise.png` | `3` | 数字测试二维码 |
| `qr_4_counterclockwise.png` | `4` | 数字测试二维码 |
| `qr_front.png` | `Front` | 历史日志中出现过的测试内容 |
| `qr_back.png` | `Back` | 历史日志中出现过的测试内容 |

说明文件：

```text
/root/robot_ws/src/qr_decoder/assets/manifest.md
```

这些二维码也会随包安装到：

```text
/root/robot_ws/install/qr_decoder/share/qr_decoder/assets
```

## 与旧 qrcode_qr 逻辑的关系

另一个旧包位于：

```text
/root/dev_ws/src/qrcode_qr
```

它不仅识别二维码，还会根据数字奇偶执行停车、旋转、发布 `sign4return` 等控制逻辑：

```text
奇数 -> 顺时针
偶数 -> 逆时针
```

当前迁移进 `/root/robot_ws` 的 `qr_decoder` 没有包含这部分业务控制逻辑。

这样设计的原因是让二维码识别包保持清晰边界：

```text
qr_decoder 只负责识别和发布二维码内容
其它控制节点负责解释二维码含义并控制小车
```

如果后续需要恢复“二维码数字控制旋转”的功能，建议单独新增一个控制节点订阅 `/sign`，不要把控制逻辑直接写回 `qr_decoder`。

## 已完成验证

已经完成以下验证：

```bash
colcon build --packages-select qr_decoder
ros2 pkg prefix qr_decoder
ros2 pkg executables qr_decoder
ros2 launch qr_decoder qr_decoder.launch.py --show-args
ldd /root/robot_ws/install/qr_decoder/lib/qr_decoder/qr_decoder
```

结果：

- `qr_decoder` 构建成功。
- 包安装在 isolated install 目录：`/root/robot_ws/install/qr_decoder`。
- 可执行文件存在：`qr_decoder qr_decoder`。
- launch 参数正常。
- `libzbar`、OpenCV、ROS2 动态库均能解析，没有 `not found`。
- 生成的二维码图片已用 Python `pyzbar` 验证，能解码出预期内容。

## 注意事项

- `qr_decoder` 需要有摄像头节点发布 `/image` 压缩图像。
- 如果没有 `/image`，节点会正常启动但不会输出 `/sign`。
- 当前没有做真实摄像头实测，只完成了构建、启动和二维码资源解码验证。
- Python `cv2` 在当前环境中存在 NumPy 版本兼容问题，但本包是 C++ 节点，使用系统 OpenCV C++ 库，构建和动态库解析已经通过。
