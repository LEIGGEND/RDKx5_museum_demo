# dynamic_obstacle_avoidance

`dynamic_obstacle_avoidance` 是一个给 `/root/robot_ws` 导航栈使用的**可开关动态障碍避让功能包**。

设计目标是：

- **绕行为主**：正常绕行继续由 Nav2 本身的 local/global costmap + controller 完成。
- **停车兜底**：当障碍逼近机器人前方危险区时，由 `nav2_collision_monitor` 直接减速或停车。
- **默认关闭**：不影响现有导航流程，只有显式启用时才生效。

## 当前实现范围

当前版本使用已有的 `/scan` 2D 激光雷达作为首版感知源，封装官方
`nav2_collision_monitor`，不引入新的相机/点云依赖。

它提供两级前向防护区：

- `PolygonSlow`：前方中距离减速区
- `PolygonStop`：前方近距离停止区

## 包内容

```text
src/dynamic_obstacle_avoidance/
  package.xml
  setup.py
  setup.cfg
  README.md
  launch/
    dynamic_obstacle_avoidance.launch.py
  config/
    collision_monitor_params.yaml
  dynamic_obstacle_avoidance/
    __init__.py
```

## 调用方式

### 1. 单独启动避让功能包

```bash
cd /root/robot_ws
source envs.sh
ros2 launch dynamic_obstacle_avoidance dynamic_obstacle_avoidance.launch.py
```

如需指定参数文件：

```bash
cd /root/robot_ws
source envs.sh
ros2 launch dynamic_obstacle_avoidance dynamic_obstacle_avoidance.launch.py \
  params_file:=/root/robot_ws/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml
```

### 2. 通过导航启动链路启用（推荐）

`originbot_navigation` 已经接入本包，但默认关闭。

直接启用：

```bash
cd /root/robot_ws
source envs.sh
ENABLE_COLLISION_MONITOR=1 ./scripts/start_originbot_navigation.sh
```

或显式指定参数文件：

```bash
cd /root/robot_ws
source envs.sh
ENABLE_COLLISION_MONITOR=1 \
COLLISION_MONITOR_PARAMS_FILE=/root/robot_ws/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml \
./scripts/start_originbot_navigation.sh
```

### 3. 直接从 launch 参数启用

```bash
cd /root/robot_ws
source envs.sh
ros2 launch originbot_navigation vp100_nav.launch.py \
  enable_collision_monitor:=true \
  collision_monitor_params_file:=/root/robot_ws/src/dynamic_obstacle_avoidance/config/collision_monitor_params.yaml
```

## 调试建议

首次调试请遵守“先不动车”原则：

```bash
cd /root/robot_ws
source envs.sh
ENABLE_COLLISION_MONITOR=1 START_RVIZ=0 ./scripts/start_originbot_navigation.sh
ros2 lifecycle get /collision_monitor
ros2 topic echo /scan --once
```

预期：

- `/collision_monitor` 生命周期进入 `active [3]`
- `/scan` 正常发布
- 没有实际发导航目标时，机器人不运动

## 后续扩展方向

- 将双目点云 `/StereoNetNode/stereonet_pointcloud2` 作为第二感知源接入
- 增加更细的 slowdown / stop 区域调参
- 对接上层导航管理服务，实现显式 enable/disable 服务控制
