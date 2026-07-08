# 博物馆智能导览机器人作品说明（整理稿）

> 说明：本文依据 `/root/robot_ws` 当前工作区中的源码、配置、运行手册和项目记忆整理。对工作区中尚未提供的 CAD、PCB、实物照片等资料，文中以图位建议方式保留。

## 摘要

本项目面向文博场馆人工讲解资源紧张、服务时长受限、讲解质量难统一等实际问题，设计并实现了一套基于地平线 RDK X5 嵌入式平台与 ROS2 框架的博物馆智能导览机器人系统。系统围绕“展品识别、语音讲解、知识问答、自主导航、触屏交互”五条主线展开，形成从观众触发到机器人响应的端到端服务闭环。当前工作区已具备三类展品的知识配置、讲解文本与导航目标，支持通过二维码识别、触摸屏按钮、语音指令，以及可选的双目指向识别触发展品选择；识别结果统一汇入 `/sign` 与展品目录，由 `museum_guide` 节点完成欢迎语、展品介绍、追问应答和导航意图解析。语音链路接入 `sensevoice_ros2` 与 TTS 模块，支持唤醒词、短时连续对话、多轮追问以及导航确认；导航链路以 `museum_navigation_manager` 为编排核心，联动地图、语义标注、AMCL 定位与 Nav2 执行器，实现指定展品前往、展品巡航、到达确认和讲解续接；界面链路包括本地触屏控制面板与浏览器 kiosk 展示界面，便于现场调试、状态查看和操作接管。针对复杂场馆环境，系统还提供可切换的动态障碍物安全层，并通过语义地图、到达事件和对话状态主题把感知、讲解和导航串联起来。整体方案兼顾嵌入式部署、模块化扩展与现场可运维性，可作为人工讲解的有效补充，为文博场景提供标准化、连续化、可复制的导览服务能力。

## 第一部分  作品概述

### 1.1 功能与特性

系统已形成“识别展品-自动讲解-追问应答-带路前往-到达续讲”的完整服务闭环。观众可通过二维码、语音指令、触摸屏按钮，以及可选的双目指向识别触发展品选择；系统统一使用展品 ID 作为内部协同标识，自动完成欢迎语播报、展品简介生成、上下文问答和导航请求下发。导航完成后，机器人还能再次确认是否继续讲解，提升交互自然度与连贯性。

### 1.2 应用领域

本作品适用于博物馆、纪念馆、科技馆、文化展厅、企业展馆等需要固定知识讲解与定点参观引导的场景。对于讲解员数量不足、参观高峰密集、展厅路线标准化程度较高的环境，机器人可以承担基础导览、分流接待、展品问答和路线带领等任务，并与人工讲解形成互补。

### 1.3 主要技术特点

系统采用 ROS2 分布式节点架构，将讲解、导航、界面、视觉触发和设备控制拆分为独立软件包，便于调试与复用。语音侧通过唤醒窗口、对话状态、TTS 忙碌状态等机制控制交互节奏；导航侧将 `museum_guide.yaml` 中的展品知识与 `semantic_map_museum_map_v2.yaml` 中的空间位姿统一成展品目录；识别侧同时保留二维码触发链路和可选的双目指向识别链路；界面侧同时提供触摸屏控制面板和 HTTP+kiosk 展示界面。整体配置以 YAML 和 runbook 为核心，易于部署、扩展和复现实验。

### 1.4 主要性能指标

| 指标项 | 当前工作区可验证值 |
| --- | --- |
| 已登记展品数量 | 3 个 |
| 多轮对话历史上限 | 4 轮 |
| 唤醒后有效输入窗口 | 8.0 s |
| 大模型请求超时 | 20.0 s |
| TTS 单段最大长度 | 90 字 |
| 导航软到达容差 | 0.35 m |
| 指向识别稳定判定窗口 | 0.5 s |

### 1.5 主要创新点

1. 以统一展品 ID 贯通识别、讲解、导航与界面，降低多模块耦合成本。
2. 在语音导航中引入别名和拼音容错，增强 ASR 误差下的可用性。
3. 通过 `arrival_event` 与软到达判定，把导航结果自然衔接到讲解问答流程。
4. 采用可开关的安全层设计，在不破坏默认行为的前提下增强动态避障能力。

### 1.6 设计流程

系统遵循“需求分析-地图建立-展品建库-模块开发-整机联调-实机验证”的工程路径。先完成地图、展品知识与语义标注，再依次打通语音、导航、界面与视觉触发链路，最后用启动脚本、runbook 和自动化测试固化部署过程。

```mermaid
flowchart LR
    A[需求分析] --> B[场馆建图与定位]
    B --> C[展品知识整理与语义标注]
    C --> D[语音/识别/导航/界面模块开发]
    D --> E[整机联调]
    E --> F[实机验证与运维文档固化]
```

## 第二部分  系统组成及功能说明

### 2.1 整体介绍

本系统以 RDK X5 作为嵌入式主控，围绕语音、视觉、导航和交互构建统一导览架构。观众输入可以来自语音、扫码、触摸屏，或可选的双目指向识别；系统通过统一主题和服务接口将各模块连接为闭环，使“识别哪件展品”“讲解哪件展品”“带去哪个展品”始终保持一致。

```mermaid
flowchart LR
    Mic[麦克风] --> ASR[sensevoice_ros2]
    Cam[相机/二维码输入] --> QR[qr_decoder]
    Stereo[双目+手部关键点] --> Pointing[museum_pointing_selector]
    Panel[robot_touch_panel]
    Kiosk[museum_ui / Chromium]

    ASR -->|/asr_text| Guide[museum_guide]
    QR -->|/sign| Guide
    Pointing -->|/sign| Guide
    QR -->|/sign| Kiosk
    Pointing -->|/sign| Kiosk

    Guide -->|/tts_text| TTS[matcha_tts / hobot_tts]
    TTS --> Speaker[扬声器]

    Guide -->|/museum_navigation/go_to_exhibit| NavMgr[museum_navigation_manager]
    Panel -->|topic / service / launch| NavMgr
    NavMgr -->|Nav2 / mock executor| NavBase[originbot_navigation + AMCL + Nav2]
    NavBase --> Chassis[底盘执行]
    Lidar[VP100 激光雷达] --> NavBase

    NavMgr -->|/museum_navigation/arrival_event| Guide
    NavMgr -->|status / arrival_event| Kiosk
    Guide -->|dialog_state / tts_busy| Panel
```

整体上，`museum_guide` 负责“说什么”和“何时说”，`museum_navigation_manager` 负责“去哪里”和“何时到”，`originbot_navigation` 负责“怎么走”，`robot_touch_panel` 与 `museum_ui` 负责“如何给人看、给人控”，而二维码与双目指向识别负责“当前目标是谁”。

### 2.2 硬件系统介绍

#### 2.2.1 硬件整体介绍

从工作区中的配置、驱动和运行脚本来看，系统当前硬件由嵌入式主控、底盘、激光雷达、相机、音频设备和触摸显示终端组成。

| 硬件单元 | 作用 | 工作区依据 |
| --- | --- | --- |
| 地平线 RDK X5 | 主控计算平台，承载 ROS2 节点、语音链路和界面服务 | 实施方案、runbook、启动脚本 |
| 移动底盘 + 串口控制器 | 运动执行、蜂鸣器、灯光、IMU 校准等 | `robot_touch_panel/chassis_control.py` |
| VP100 激光雷达 | 2D 建图、定位与导航避障输入 | `vp100_ros2`、`originbot_slam.md` |
| 相机 / 双目相机 | 二维码识别、双目深度与指向识别 | `qr_decoder`、`stereo/`、`museum_pointing_selector` |
| 麦克风 + 扬声器 | 语音采集与播报 | `sensevoice_ros2`、`matcha_tts`、`robot_audio_ctl.sh` |
| 触摸显示终端 | 本地控制面板、浏览器 kiosk 展示 | `robot_touch_panel`、`museum_ui` |

#### 2.2.2 机械设计介绍

按比赛文档要求，这一小节最好从整机到局部给出外形、安装位和组件设计图。但就当前工作区而言，还没有直接存放整机 CAD、三维装配图、爆炸图或结构尺寸图，因此现阶段能够可靠说明的内容主要是“机械集成关系”和“传感器安装假设”，还不足以展开到完整的结构设计图说明。基于现有 runbook、TF 关系和启动参数，可以确认系统以移动底盘为统一机械基座，激光雷达、相机和显示交互部件围绕该基座完成集成。

```mermaid
graph TD
    map --> odom
    odom --> base_footprint
    base_footprint --> base_link
    base_footprint --> laser_link
    base_link --> camera_link
```

现有资料可支持的机械结论主要有三点：第一，激光雷达通过 `base_footprint -> laser_link` 的静态关系接入导航坐标体系，可说明其固定安装在底盘参考系上；第二，双目相机当前采用正装安装假设，相关文档明确指出现有物理安装不需要 90° 图像旋转；第三，指向识别链路中 `base_link -> camera_link` 的 `0 0 0.20` 仅是默认静态变换参数，用于匹配当前相机安装假设，仍应以实物测量值为准，不宜直接当作最终结构尺寸写入正式作品说明。

因此，这一节如果直接按“机械设计介绍”提交，主要有三个问题：一是缺少整机结构图、局部安装图和尺寸标注，难以体现“从总体到局部”的设计过程；二是当前文字更多在说明坐标关系和安装假设，而不是壳体、支架、连接件等机械部件本身的设计；三是相机安装高度和姿态目前属于可配置参数，不应表述为已完全定型的机械尺寸。

比较稳妥的写法是把本节先落成“机械集成说明（现有资料版）”，并在后续补入以下图件后再升级为正式机械设计章节：整机正面图、45°实物图、激光雷达安装图、双目相机安装图、触摸屏固定方式示意图，以及底盘-雷达-相机之间的关键安装尺寸图。

#### 2.2.3 电路各模块介绍

当前工作区未包含 SCH 原理图或 PCB 版图源文件，但从设备配置与接口代码可以整理出主要电路/接口关系，如表所示。

| 模块 | 关键输入 | 关键输出 | 说明 |
| --- | --- | --- | --- |
| 音频模块 | 麦克风采集、ALSA 设备映射 | `ASR_DEVICE`、`PLAYBACK_DEVICE` | `config/robot_audio.env` 固定使用 `E3` 设备名 |
| 底盘控制模块 | 串口 `/dev/ttyACM0` 等 | 速度、RGB、蜂鸣器、IMU 校准命令 | 230400 波特率，X-Protocol 风格帧封装 |
| 激光雷达模块 | USB 串口设备 | `/scan` | `vp100_ros2` 驱动供导航与安全层使用 |
| 二维码视觉模块 | 相机图像 | `/sign` | 识别后向讲解与界面统一发布展品 ID |
| 双目指向模块 | 左目图像、深度、相机内参、手部关键点 | `/museum_pointing/debug`、`/sign` | 稳定命中后才前送展品 ID |
| 显示交互模块 | 触摸输入、HTTP 请求 | 本地界面与状态回显 | 包括 `robot_touch_panel` 与 `museum_ui` |

建议在此处补充接线图、底盘控制板照片、音频板卡照片、激光雷达接线照片以及相机/显示终端接口示意图，并在图中标出 USB、串口、音频输入输出和供电连接。

### 2.3 软件系统介绍

#### 2.3.1 软件整体介绍

软件系统采用 ROS2 多包协同方式部署在 RDK X5 平台上，按功能可分为交互层、编排层、感知层与执行层。交互层包括触摸屏控制面板 `robot_touch_panel` 和 HTTP 展示界面 `museum_ui`；编排层包括讲解问答节点 `museum_guide` 与导航管理节点 `museum_navigation_manager`；感知层包括 `sensevoice_ros2`、`qr_decoder`、`museum_pointing_selector` 等；执行层包括 TTS、导航底座、底盘驱动和激光雷达驱动。当前工作区还保留了 OpenAI-compatible 大模型接口以及本地语音大模型链路 runbook，便于后续在云端与端侧之间灵活切换。

```mermaid
flowchart TB
    UI[交互层<br/>robot_touch_panel / museum_ui]
    Orchestration[编排层<br/>museum_guide / museum_navigation_manager]
    Perception[感知层<br/>ASR / QR / Pointing / Semantic Map]
    Execution[执行层<br/>TTS / Nav2 / Chassis / Lidar]
    UI --> Orchestration
    Perception --> Orchestration
    Orchestration --> Execution
    Execution --> UI
```

#### 2.3.2 软件各模块介绍

##### 2.3.2.1 展品识别与触发模块

该模块负责把“观众正在关注哪件展品”转换为统一的展品 ID。当前工作区中有两条主链：一条是二维码识别链，由相机图像输入 `qr_decoder` 后输出 `/sign`；另一条是可选双目指向链，由 `museum_pointing_selector` 订阅手部关键点、深度图与语义地图，在 `map` 坐标系中完成目标判定后将稳定命中的结果转发到 `/sign`。

```mermaid
flowchart LR
    A[相机图像] --> B[qr_decoder]
    C[左目图像+深度+手部关键点] --> D[museum_pointing_selector]
    B --> E[/sign]
    D --> F[/museum_pointing/debug]
    D --> E
    E --> G[museum_guide]
    E --> H[museum_ui]
```

| 项目 | 内容 |
| --- | --- |
| 关键输入 | `/image` 或压缩图像、`/StereoNetNode/rectify_left_image`、`/StereoNetNode/stereonet_depth`、`/hobot_hand_lmk_detection` |
| 关键输出 | `/sign`、`/museum_pointing/debug`、`/museum_pointing/debug_markers` |
| 关键参数 | `exhibit_ids`、`exhibit_aliases`、`stability_hold_window_sec=0.5`、`stability_min_confidence=0.7` |

##### 2.3.2.2 语音讲解与问答模块

`museum_guide` 是整套系统的交互核心。它订阅 `/asr_text` 与 `/sign`，根据唤醒词、当前展品上下文、到达事件和对话状态决定播报内容，并把文本发布到 `/tts_text`。当 API 网关不可用时，系统会自动回退到本地展品简介，保证讲解流程不中断。对于导航意图，它还能基于别名和拼音相似度完成模糊匹配与确认式交互。

```mermaid
flowchart LR
    Mic[麦克风] --> ASR[sensevoice_ros2]
    ASR -->|/asr_text| Guide[museum_guide]
    Sign[/sign] --> Guide
    Arrival[/museum_navigation/arrival_event] --> Guide
    Guide -->|/tts_text| TTS[TTS 节点]
    Guide -->|/museum_navigation/go_to_exhibit| NavReq[导航请求]
    Guide -->|/museum_guide/dialog_state| State[对话状态]
```

| 项目 | 内容 |
| --- | --- |
| 关键输入 | `/asr_text`、`/sign`、`/museum_navigation/status`、`/museum_navigation/arrival_event` |
| 关键输出 | `/tts_text`、`/museum_guide/tts_busy`、`/museum_guide/dialog_state`、`/museum_guide/dialog_active`、`/museum_navigation/go_to_exhibit` |
| 关键变量 | `wake_active_window_sec`、`dialog_history_turn_limit`、`navigation_direct_match_threshold`、`navigation_confirm_match_threshold`、`max_response_chars` |

模块内部先用唤醒词打开输入窗口，再根据问题类型进入能力介绍、展品问答、导航请求或退出会话等分支；如果处于到达后的引导确认阶段，则优先处理“是否开始讲解”的确认逻辑。展品知识从 Markdown 文件动态加载，因此扩展新展品时只需补充配置和展品文档即可。

##### 2.3.2.3 导航编排与定位模块

`museum_navigation_manager` 负责将“去哪件展品”的业务请求转换为导航动作，并维护状态机。它从 `museum_guide.yaml` 与 `semantic_map_museum_map_v2.yaml` 生成统一展品目录，支持 `mock` 与 `nav2` 两种执行器；当选择 `nav2` 执行器时，会先检查 AMCL 定位是否就绪，再将目标位姿下发给 `navigate_to_pose`。导航到达后，模块通过 `/museum_navigation/arrival_event` 通知讲解和界面模块；若 Nav2 未显式成功，但机器人已进入目标附近，也可通过软到达判定完成流程闭环。

```mermaid
flowchart LR
    Req[/museum_navigation/go_to_exhibit] --> Resolve[展品目录解析]
    Resolve --> StateMachine[导航状态机]
    StateMachine --> Executor[mock / nav2 执行器]
    Executor --> AMCL[AMCL 就绪性检查]
    AMCL --> Nav2[NavigateToPose]
    Nav2 --> Status[/museum_navigation/status]
    Nav2 --> Arrival[/museum_navigation/arrival_event]
    Arrival --> Guide[museum_guide]
    Arrival --> UI[museum_ui]
```

| 项目 | 内容 |
| --- | --- |
| 关键输入 | `/museum_navigation/go_to_exhibit`、`/amcl_pose`、语义地图位姿、导航运行时包 |
| 关键输出 | `/museum_navigation/status`、`/museum_navigation/status_summary`、`/museum_navigation/arrival_event`、`/museum_navigation/active_target` |
| 关键变量 | `arrival_validation_xy_tolerance=0.25`、`soft_arrival_xy_tolerance=0.35`、`executor_type` |

此外，导航系统还具备展品巡航、取消导航、恢复巡航、模拟到达与模拟失败等接口，并可选接入 `dynamic_obstacle_avoidance` 安全层，在不改变默认流程的前提下增强动态障碍物防护能力。

##### 2.3.2.4 界面与运维模块

界面模块分为两部分：`robot_touch_panel` 负责面向运维人员和现场操作员的本地控制，`museum_ui` 负责面向观众的可视化展示。前者采用 `tkinter` 实现零额外 GUI 依赖的触摸面板，支持语音、导航、建图、灯光、蜂鸣器、底盘控制和状态查看；后者通过内嵌 HTTP 服务对外提供展品展示页和健康状态页，并可由 Chromium 以 kiosk 方式全屏运行。

```mermaid
flowchart LR
    Operator[操作员触摸输入] --> Panel[robot_touch_panel]
    Panel --> Launch[启动/停止脚本]
    Panel --> Topic[话题与服务控制]
    Sign[/sign] --> UI[museum_ui]
    Arrival[/museum_navigation/arrival_event] --> UI
    UI --> HTTP[/api/state /api/health]
    HTTP --> Kiosk[Chromium Kiosk]
```

| 项目 | 内容 |
| --- | --- |
| 关键输入 | `/bat_vol`、`/museum_navigation/status_summary`、`/museum_guide/tts_busy`、`/sign`、`/museum_navigation/arrival_event` |
| 关键输出 | 导航控制按钮、底盘串口控制、HTTP 状态页、展品可视化界面 |
| 关键参数 | `http_port=8765`、电池阈值、唯一导航管理节点名前缀 |

触摸屏控制面板还集成了电池状态显示、导航快捷按钮和设备状态门控，便于在现场一键拉起整套导览系统。`museum_ui` 则通过图片、年代、材质、尺寸和描述信息，将语音讲解同步呈现为可浏览的展品信息界面。

## 第三部分  完成情况及性能参数

### 3.1 整体介绍

截至当前工作区，系统已经完成从展品触发、语音讲解、多轮追问、语音导航、到达确认到界面联动的端到端软件闭环，并配套形成了一键启动脚本、tmux 演示脚本、建图/导航/语音/触屏/指向标注等运行手册。建议在本节插入整机正面图、45°全景图以及运行现场照片，以展示机器人外观与场景适配效果。

### 3.2 工程成果

#### 3.2.1 机械成果

现有工作区已通过 TF 关系和导航/视觉集成方式固化了底盘、激光雷达与相机之间的空间关系，能够支撑导航与视觉触发共用统一坐标体系。建议在此处补充整机外观照片、相机安装照片、激光雷达安装照片和 45°运行姿态照片。

#### 3.2.2 电路成果

工作区已完成音频设备稳定映射、底盘串口控制协议封装、激光雷达驱动接入和显示/输入终端的软件侧对接，可支撑实机语音播报、运动控制、灯光蜂鸣器联动和传感器采集。建议在此处补充音频板卡、底盘控制器、接线总览和供电布置照片。

#### 3.2.3 软件成果

软件成果主要包括：`museum_guide` 讲解问答节点、`museum_navigation_manager` 导航编排节点、`originbot_navigation` 建图定位与导航包、`robot_touch_panel` 触摸屏控制面板、`museum_ui` kiosk 展示界面，以及 `museum_pointing_selector` 可选双目指向识别扩展。建议在此处插入触摸屏控制面板截图、浏览器 kiosk 展示界面截图、tmux 演示界面截图以及指向识别调试图。

### 3.3 特性成果

| 成果项 | 当前完成情况 | 量化指标或依据 |
| --- | --- | --- |
| 展品知识接入 | 已完成 3 个展品的知识配置、别名配置与展品文档接入 | `museum_guide.yaml` 中 `exhibit_001~003` |
| 多轮语音交互 | 已支持唤醒、追问、退出会话、到达后确认 | 对话历史 4 轮，唤醒窗口 8 s，对话窗口 20 s |
| 语音导航容错 | 已支持别名匹配、拼音辅助与确认式导航 | `voice_intents.py` + 模糊阈值配置 |
| 导航到达联动 | 已支持硬到达、软到达与到达后续讲 | 软到达容差 0.35 m，到达验证容差 0.25 m |
| 指向识别扩展 | 已实现稳定命中后转发 `/sign` | 稳定窗口 0.5 s，最小置信度 0.7 |
| 软件验证成果 | 已完成核心包自动化构建与测试 | `museum_guide` 27 项测试通过，导航管理 20 项测试通过，触屏导航相关 29 项测试通过 |

## 第四部分  总结

### 4.1 可扩展之处

后续可从四个方向继续扩展：一是扩充展品数量和知识粒度，建立更大规模的结构化知识库；二是将开放式问答进一步迁移到本地端侧模型，降低对外部网关依赖；三是补充完整 CAD、原理图、PCB 和整机照片，完善作品工程文档；四是增强多传感器融合能力，将指向识别、避障安全层和更复杂路线规划进一步统一到实机长期运行框架中。

### 4.2 心得体会

本项目最大的体会，不在于某一个单点算法本身有多复杂，而在于如何把异构硬件、不同运行节奏的软件模块和真实场景中的人机交互需求真正拼成一个稳定系统。仅从功能名称看，“语音讲解”“展品识别”“自主导航”似乎是三件事，但在工程落地时，它们必须共享一套统一的展品标识、统一的时序约束和统一的异常处理逻辑，否则就会出现识别的是一个展品、导航去的是另一个展品、界面展示又是第三个展品的割裂现象。当前工作区中最有价值的工程经验，正是通过 `/sign`、`/museum_navigation/go_to_exhibit`、`/museum_navigation/arrival_event`、`/museum_guide/dialog_state` 等主题把这些模块串成了闭环。

另一个重要体会是，真实机器人系统必须优先考虑“能稳定运行多久”，而不是只追求“某个功能曾经跑通过一次”。例如，音频设备名称会漂移，因此需要稳定的 ALSA 设备映射；导航系统并不是 action 返回成功就万事大吉，因此还需要软到达判定和 AMCL 就绪性检查；对话系统也不能把连续语音都当作命令，因此必须有唤醒窗口、TTS 忙碌状态和到达后二次确认。看似额外增加了状态逻辑，实际上却显著提升了系统在现场使用时的可控性和可解释性。

最后，本项目也说明，文博导览机器人不是单纯的“会走路的音箱”，而是一个需要兼顾内容组织、交互节奏、空间理解与运维便利性的综合系统。只有把知识文档、地图标注、运行脚本、测试用例和操作手册同时做好，作品才具备从实验室演示走向真实场馆部署的基础。后续若继续完善实物结构、补齐电路和机械图纸、扩大展品规模并强化端侧智能能力，该系统仍有较大的拓展潜力。

## 第五部分  参考文献

[1] Open Robotics. ROS 2 Documentation[EB/OL]. [2026-07-03]. https://docs.ros.org/en/humble/.

[2] Open Source Robotics Foundation. Navigation2 Documentation[EB/OL]. [2026-07-03]. https://docs.nav2.org/.

[3] Cartographer Authors. Cartographer ROS Integration Documentation[EB/OL]. [2026-07-03]. https://google-cartographer-ros.readthedocs.io/.

[4] ROS 2 Documentation. nav2_amcl Package Reference[EB/OL]. [2026-07-03]. https://docs.ros.org/en/humble/p/nav2_amcl/.

[5] D-Robotics. RDK X5 Developer Documentation[EB/OL]. [2026-07-03]. https://developer.d-robotics.cc/.

[6] FunAudioLLM. SenseVoice[EB/OL]. [2026-07-03]. https://github.com/FunAudioLLM/SenseVoice.

[7] k2-fsa. sherpa-onnx[EB/OL]. [2026-07-03]. https://github.com/k2-fsa/sherpa-onnx.

[8] Mehta S, et al. Matcha-TTS[EB/OL]. [2026-07-03]. https://github.com/shivammehta25/Matcha-TTS.

[9] ggml-org. llama.cpp[EB/OL]. [2026-07-03]. https://github.com/ggml-org/llama.cpp.

[10] OpenCV. QRCodeDetector Class Reference[EB/OL]. [2026-07-03]. https://docs.opencv.org/4.x/de/dc3/classcv_1_1QRCodeDetector.html.

[11] ZBar Project. ZBar Bar Code Reader[EB/OL]. [2026-07-03]. https://github.com/mchehab/zbar.
