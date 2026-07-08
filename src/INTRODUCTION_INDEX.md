# 功能包简介索引

本索引汇总 `/root/robot_ws/src` 下各功能包的中文一句话简介，便于快速浏览与跳转。

- `src/amcl_global_localizer/introduction.md`：这个功能包负责基于 AMCL 的指令式全局重定位，帮助机器人在地图中重新找回自身位置。
- `src/closing_mode/introduction.md`：这个功能包负责闭馆巡场流程，包括固定路线行驶、人员交互提醒与闭馆播报。
- `src/dynamic_obstacle_avoidance/introduction.md`：这个功能包负责在博物馆导航过程中切换动态避障策略，并在局部绕行失败时退回到安全停车。
- `src/hobot_llamacpp/introduction.md`：这个功能包负责在地平线平台上提供基于 llama.cpp 的本地大模型推理能力。
- `src/hobot_tts/introduction.md`：这个功能包负责文本转语音播报，把机器人生成的文本内容输出为可播放语音。
- `src/matcha_tts/introduction.md`：这个功能包负责基于 Matcha 和 sherpa-onnx 的文本转语音播报，是当前项目接入的主用 TTS 节点。
- `src/museum_guide/introduction.md`：这个功能包负责博物馆讲解管理，包括二维码触发展品讲解和语音问答/导航请求处理。
- `src/museum_navigation_manager/introduction.md`：这个功能包负责展品目标解析、导航流程编排、巡航控制与导航状态发布。
- `src/museum_pointing_selector/introduction.md`：这个功能包负责根据近距离感知与指向信息判断游客指向的展品，并把稳定结果转发到既有展品触发通道。
- `src/museum_pointing_selector_gui/introduction.md`：这个功能包负责展品指向选择器的独立标注图形界面，用来编辑语义地图上的展品位置与区域。
- `src/museum_ui/introduction.md`：这个功能包负责博物馆讲解前端界面，提供展品展示、三维浏览和 ROS2 交互能力。
- `src/originbot_navigation/introduction.md`：这个功能包负责博物馆讲解机器人使用的 OriginBot 建图、定位、导航启动与参数配置。
- `src/person_follower/introduction.md`：这个功能包负责根据人体检测结果控制机器人跟随指定人员移动。
- `src/qr_decoder/introduction.md`：这个功能包负责从相机图像中识别二维码，并输出可供机器人逻辑使用的标识结果。
- `src/robot_touch_panel/introduction.md`：这个功能包负责机器人触摸控制面板，统一提供讲解、导航、调试和外设控制入口。
- `src/sensevoice_ros2/introduction.md`：这个功能包负责语音识别，把麦克风输入转换成可供机器人使用的文本结果。
- `src/tarkbot_robot/introduction.md`：这个功能包负责 Tarkbot 机器人底层通用模型、话题与启动基础配置。
- `src/vp100_ros2/introduction.md`：这个功能包负责 VP100 激光雷达在 ROS2 下的设备驱动与数据发布。
- `src/ydlidar_ros2_driver/introduction.md`：这个功能包负责 YDLIDAR 系列激光雷达在 ROS2 下的设备驱动与数据发布。
