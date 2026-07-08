# rdk_x5_museum_guide

ROS 2 workspace for a museum guide robot on Horizon RDK X5.

This repository is prepared as a lightweight GitHub snapshot of the important source code and runbooks from `robot_ws`. Large local artifacts, generated outputs, and model assets are intentionally excluded so the repository stays under `100MB`.

## What this workspace contains

- `src/museum_guide`: exhibit narration, dialog flow, and navigation intent parsing.
- `src/museum_navigation_manager`: exhibit target resolution, navigation orchestration, and arrival events.
- `src/museum_pointing_selector`: pointing-based exhibit selection using stereo/depth inputs.
- `src/robot_touch_panel`: local operator touch panel for launch, status, and robot control.
- `src/museum_ui`: kiosk-style exhibit display and HTTP status pages.
- `src/qr_decoder`, `src/originbot_navigation`, `src/vp100_ros2`, and related support packages.
- `scripts/`, `config/`, `systemd/`, and `docs/` for deployment and operations.

## What is intentionally excluded

The GitHub version does not include heavyweight local dependencies or runtime outputs, including:

- `src/llama.cpp/`
- `src/sensevoice_ros2/SenseVoiceGGUF/`
- `src/hobot_tts/wetts/`
- local `matcha_tts` model files (`*.onnx`, `*.fst`)
- `src/museum_guide/audio/prerecorded/`
- `build/`, `install/`, `log/`
- internal engineering workflow docs and planning history
- demo audio, generated diagrams, and backup files

These assets exist locally for runtime use, but they are not needed to review the project structure or the core application logic.

## External dependency note

`src/hobot_llamacpp/llama.cpp` is kept as a lightweight symlink because the package is designed to build against a sibling `src/llama.cpp` checkout. The symlink itself is tiny, but it is only useful after you restore the real `src/llama.cpp` tree locally, following the package instructions in `src/hobot_llamacpp/README.md`.

## Key documents

- `README_cn.md`: Chinese overview of the repository.
- `museum_guide_robot_writeup.md`: full project write-up and system description.
- `docs/runbooks/`: launch and operations guides.
- `src/INTRODUCTION_INDEX.md`: one-line package index.

## Quick start

1. Clone the repository.
2. Restore any omitted third-party packages or model assets required for your local deployment.
3. If you want to build `hobot_llamacpp`, clone `llama.cpp` into `src/llama.cpp`; the exported `src/hobot_llamacpp/llama.cpp` symlink expects that layout.
4. From the workspace root, load the environment:

```bash
source envs.sh
```

5. Build the workspace:

```bash
colcon build
```

6. Use the runbooks in `docs/runbooks/` for package-specific launch commands.

## Notes for GitHub maintenance

- Keep the repository focused on source code, configuration, and documentation.
- Do not commit model weights, generated media, or `build/install/log` outputs.
- Do not re-add internal workflow notes, planning archives, or prerecorded deployment audio to the public repo.
- If large dependencies must be shared, use release artifacts or a separate storage path instead of normal Git history.
