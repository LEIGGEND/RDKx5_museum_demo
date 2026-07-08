# rdk_x5_museum_guide

这是一个基于 Horizon RDK X5 和 ROS 2 的博物馆智能导览机器人工作区。

当前仓库作为 `robot_ws` 的轻量级 GitHub 代码快照，只保留重要源码、配置和运行文档；大型本地依赖、生成产物和模型资源被有意排除，以便代码库总量控制在 `100MB` 以内。

## 仓库包含的核心内容

- `src/museum_guide`：展品讲解、对话流程和导航意图解析。
- `src/museum_navigation_manager`：展品目标解析、导航编排和到达事件发布。
- `src/museum_pointing_selector`：基于双目/深度输入的指向选品逻辑。
- `src/robot_touch_panel`：本地运维触摸控制面板。
- `src/museum_ui`：面向观众的展品展示界面和 HTTP 状态页。
- `src/qr_decoder`、`src/originbot_navigation`、`src/vp100_ros2` 等配套功能包。
- `scripts/`、`config/`、`systemd/`、`docs/` 中的部署与运维内容。

## 有意不纳入 GitHub 的内容

为了控制仓库体积并避免提交本地产物，以下内容默认不纳入 GitHub 版本：

- `src/llama.cpp/`
- `src/sensevoice_ros2/SenseVoiceGGUF/`
- `src/hobot_tts/wetts/`
- `matcha_tts` 的本地模型文件（`*.onnx`、`*.fst`）
- `src/museum_guide/audio/prerecorded/`
- `build/`、`install/`、`log/`
- 内部工程流程文档与计划历史
- 演示音频、生成图文件、备份文件

这些内容可在本地部署环境中单独保留，但不适合直接进入常规 Git 历史。

## 外部依赖说明

`src/hobot_llamacpp/llama.cpp` 会保留为一个很小的符号链接，因为这个功能包本来就依赖同级目录下的 `src/llama.cpp` 代码树进行编译。符号链接本身几乎不占体积，但只有在你按 `src/hobot_llamacpp/README.md` 的说明把真实 `src/llama.cpp` 补回本地后，它才是有效的。

## 重要文档

- `README.md`：英文版仓库说明。
- `museum_guide_robot_writeup.md`：项目整体说明与系统整理稿。
- `docs/runbooks/`：启动、调试、部署手册。
- `src/INTRODUCTION_INDEX.md`：各功能包一句话简介索引。

## 快速开始

1. 克隆仓库。
2. 根据本地部署需要，补齐被排除的大模型、语音模型或第三方依赖。
3. 如果要编译 `hobot_llamacpp`，需要把 `llama.cpp` 克隆到 `src/llama.cpp`；导出的 `src/hobot_llamacpp/llama.cpp` 符号链接默认就是指向这个位置。
4. 在工作区根目录加载环境：

```bash
source envs.sh
```

5. 编译工作区：

```bash
colcon build
```

6. 结合 `docs/runbooks/` 中的说明启动对应功能。

## GitHub 维护建议

- GitHub 仓库只保留源码、配置和文档。
- 不要提交模型权重、演示媒体文件和 `build/install/log` 目录。
- 不要把内部工作流文档、计划归档和预录音部署资源重新加入公开仓库。
- 如果必须共享大文件，建议使用 Release 附件、对象存储或单独下载链接，而不是直接放进普通 Git 提交历史。
