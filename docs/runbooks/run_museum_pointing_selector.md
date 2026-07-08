# Museum Pointing Selector Runbook

This runbook covers the operator workflow for the stereo arm-pointing museum
guide feature: bringing up the selector alongside the existing museum demo,
capturing exhibit annotations against the current map, saving them into the
package's semantic map file, reloading the file to confirm the loader accepted
it, and running the verification commands that prove the package still works
after a change.

The selector package, its launch files, the operator annotation script, and
the integration with `scripts/start_museum_demo.sh` are all in place as of
2026-06-07. This runbook is the operator-facing entry point; the design and
checkpoint details live in:

```text
docs/superpowers/specs/2026-06-07-stereo-pointing-museum-guide-design.md
docs/project_memory/2026-06-07-stereo-pointing-museum-guide.md
docs/project_memory/2026-06-07-museum-pointing-tf-validation.md
```

## Load Workspace

Always start from the project environment:

```bash
cd /root/robot_ws
source envs.sh
```

## Setup

### Package availability

The selector lives in the `museum_pointing_selector` package. Verify the
package source tree before doing anything else:

```bash
test -d /root/robot_ws/src/museum_pointing_selector
test -f /root/robot_ws/src/museum_pointing_selector/package.xml
test -f /root/robot_ws/src/museum_pointing_selector/setup.py
```

Verify the operator annotation script:

```bash
test -f /root/robot_ws/scripts/museum_pointing_annotate.py
```

Build the selector and any package whose launch/config the annotation script
relies on:

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select museum_pointing_selector
```

### Stereo bringup

The selector needs the stereo pipeline live so the annotation step can sample
depth against the same frames the runtime will see. The current physical
stereo mount is upright, so the local bringup defaults keep both the MIPI image
rotation and calibration rotation at `0.0`.

For the split live pipeline used on the robot, start MIPI first and then let
StereoNet consume the already-published `/image_combine_raw` stream:

```bash
cd /root/robot_ws
source envs.sh
bash stereo/run_cam.sh
bash stereo/run_stereo.sh --use_mipi_cam False
```

`stereo/run_cam.sh` is expected to use the vendor dual-channel launch path with
the locally verified split-camera defaults (`640x352` primary stream,
`1920x1080` sub stream, `gdc_enable=True`, upright `rotation=0.0`). If
`run_cam.sh` fails, fix that first before starting any detector or selector
node, because `/image_combine_raw` and its camera-info topics are the required
StereoNet inputs.

For a single-process StereoNet bringup, this is also valid and now uses the
same no-rotation default:

```bash
cd /root/robot_ws
source envs.sh
bash stereo/run_stereo.sh
```

Expected stereo topics the selector consumes:

```text
/StereoNetNode/rectify_left_image
/StereoNetNode/stereonet_depth
/StereoNetNode/stereonet_pointcloud2
/StereoNetNode/left_camera_info
/StereoNetNode/right_camera_info
```

Expected camera frames when the selector TF bridge is enabled:

```text
camera_link
camera_optical_frame
```

The physical mount stays on `camera_link`. When `camera_frame` is set to
`camera_optical_frame`, the launch now adds a separate
`camera_link -> camera_optical_frame` static transform so RViz and legacy tools
can still resolve `camera_link` directly.

### Static fixture capture and replay

When you want to test the pointing chain without keeping a person in front of
the camera, capture one left-image/depth/camera-info snapshot and replay it on
the selector input topics.

Capture one fixture from the live stereo topics:

```bash
cd /root/robot_ws
source envs.sh
python3 scripts/pointing_fixture.py capture --output-dir /tmp/pointing_fixture
```

The snapshot directory contains:

```text
/tmp/pointing_fixture/left_image.json + left_image.bin
/tmp/pointing_fixture/depth_image.json + depth_image.bin
/tmp/pointing_fixture/camera_info.json
/tmp/pointing_fixture/fixture_manifest.json
```

Replay the snapshot back onto the same selector input topics:

```bash
cd /root/robot_ws
source envs.sh
python3 scripts/pointing_fixture.py replay --input-dir /tmp/pointing_fixture
```

The default replay topics are:

```text
/StereoNetNode/rectify_left_image
/StereoNetNode/stereonet_depth
/StereoNetNode/rectify_left_image/camera_info
```

With the replayed fixture and the detector/selector stack running, the primary
per-frame behavior topic is now:

```bash
ros2 topic echo /museum_pointing/selection
```

The selector emits these structured `state` values:

```text
CANDIDATE   confident per-frame exhibit candidate
CONFIRMED   stable gate crossed; /sign also fires
AMBIGUOUS   top candidates are too close; selector refuses to force a choice
NO_RESULT   no usable exhibit decision for this frame
TF_FAILURE  map-frame lift failed
```

Do not replay onto those default topics while the live stereo pipeline is still
publishing on them. Either stop the live camera/stereo bringup first, or replay
to alternate topic names and point the downstream detector / selector at the
alternate topics.

For static-image detector tests that reuse the replayed left image, the minimal
body/hand commands are:

```bash
source /opt/tros/humble/setup.bash
ros2 run mono2d_body_detection mono2d_body_detection --ros-args --log-level warn \
  -p model_file_name:=/opt/tros/humble/lib/mono2d_body_detection/config/multitask_body_head_face_hand_kps_960x544.hbm \
  -p model_type:=0 \
  -p is_shared_mem_sub:=0 \
  -p ros_img_topic_name:=/StereoNetNode/rectify_left_image \
  -p ai_msg_pub_topic_name:=/hobot_mono2d_body_detection

source /opt/tros/humble/setup.bash
ros2 run hand_lmk_detection hand_lmk_detection --ros-args --log-level warn \
  -p model_file_name:=/opt/tros/humble/lib/hand_lmk_detection/config/handLMKs.hbm \
  -p ai_msg_pub_topic_name:=/hobot_hand_lmk_detection \
  -p ai_msg_sub_topic_name:=/hobot_mono2d_body_detection \
  -p is_shared_mem_sub:=0 \
  -r /image_raw:=/StereoNetNode/rectify_left_image
```

### Localization baseline

Annotations are stored in `map` frame. Confirm the existing map-based
localization is running so the operator can mark exhibits against the current
`map -> camera_link` chain:

```bash
cd /root/robot_ws
source envs.sh
./scripts/start_originbot_navigation.sh
```

The map file currently in use:

```text
/root/robot_ws/src/originbot_navigation/maps/museum_map.yaml
```

If the `map -> camera_link` runtime chain is not yet verified, stop here and
resolve the TF prerequisite documented in the plan before annotating. Saving
coordinates in the wrong frame makes every annotation unusable. A fresh Nav2
startup can still show `Map Warn` until AMCL receives a `2D Pose Estimate`;
that is separate from the selector's camera-frame wiring.

## Annotation Workflow

### Annotation UX contract

The v1 operator-facing tool is a small Python script (no web editor, no GUI
install):

```text
/root/robot_ws/scripts/museum_pointing_annotate.py
```

The script is the only sanctioned way to write exhibit annotations in v1.
Hand-editing the YAML by hand is not supported.

### Storage contract

Annotated exhibit positions and regions are persisted in a single YAML file
inside the package:

```text
/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml
```

This file is:

- inside the workspace, so it is version-controlled like any other source file
- loaded at runtime by the selector's annotation loader
- the single source of truth for exhibit geometry in `map` frame
- the only file the operator needs to back up, diff, or roll back
- plain YAML in the source tree, not a runtime database, not a binary blob,
  not an external service

A sample `semantic_map.yaml` ships with the package and is overwritten by
the operator during the first capture session. Treat that sample as the
initial state, not as data the operator must preserve.

Any exhibit ID added here must already exist in
`/root/robot_ws/src/museum_guide/config/museum_guide.yaml` under
`exhibit_ids` so the existing `/sign` contract can resolve it.

Current known exhibit IDs (must be a subset of these):

```text
exhibit_001
exhibit_002
exhibit_003
```

### Capture workflow

1. Place the robot in its operating position, on the saved museum map, with
   localization converged.
2. Start stereo bringup and confirm `/StereoNetNode/rectify_left_image` is
   streaming.
3. Walk a visitor into the `0.5m` to `1.5m` near-field zone in front of the
   robot and have them extend their arm toward the target exhibit.
4. Run the annotation script with the exhibit ID and a captured pose or
   region:

   ```bash
   cd /root/robot_ws
   source envs.sh
   python3 scripts/museum_pointing_annotate.py capture \
       --exhibit-id exhibit_002
   ```

   The script reads the current stereo depth and the live `map -> camera_link`
   transform, lifts the pointing ray into `map` frame, and either records a
   pose or a small region for that exhibit ID.
5. Repeat step 4 for every exhibit that should be reachable by pointing.

### Save format

The script writes the annotation to the package config file:

```text
/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml
```

The file is plain YAML, one entry per exhibit, and lives in the source tree
so changes go through normal review and git history. A typical entry contains
the exhibit ID, the captured geometry, and the frame it is expressed in
(`map`).

### Update and delete

To correct an exhibit that was marked in the wrong spot, re-run the capture
command with the same `--exhibit-id`; the script overwrites that exhibit's
entry in place and does not create duplicates. To remove an entry entirely:

```bash
cd /root/robot_ws
source envs.sh
python3 scripts/museum_pointing_annotate.py drop \
    --exhibit-id exhibit_002
```

### Version-control expectations

After every capture or update:

1. Inspect the diff:

   ```bash
   cd /root/robot_ws
   git diff src/museum_pointing_selector/config/semantic_map.yaml
   ```

2. Confirm the diff only touches exhibit entries the operator intended to
   change.
3. Commit the updated file with a message that names the exhibits affected,
   for example:

   ```text
   museum_pointing: annotate exhibit_002, exhibit_003
   ```

4. Push the commit so the runtime on the robot can pull the new annotation
   file on its next deploy.

Never copy the annotation file outside the workspace as the primary record.
The workspace copy is the versioned source of truth. There is no
runtime-only copy, no shadow database, and no remote sync target in v1;
the file in the source tree is the only authoritative storage.

## Reload and Verification

The runtime loader reads the semantic map on startup. To confirm the loader
accepted the file you just saved, follow these checks in order.

### 1. YAML parses cleanly

```bash
cd /root/robot_ws
python3 -c "import yaml; print(len(yaml.safe_load(open('src/museum_pointing_selector/config/semantic_map.yaml'))))"
```

A non-zero integer means the file parsed. A `yaml.YAMLError` or other
exception means the file is malformed and the selector will refuse to start
until it is fixed.

### 2. Every exhibit ID is known

Every entry in the annotation file must already exist in the museum guide
config under `exhibit_ids`. Confirm the union is empty (no new IDs leaked
into the file):

```bash
cd /root/robot_ws
python3 - <<'PY'
import yaml
guide = yaml.safe_load(open('src/museum_guide/config/museum_guide.yaml'))
known = set(guide['museum_guide']['ros__parameters']['exhibit_ids'])
annotated = {e['id'] for e in yaml.safe_load(open('src/museum_pointing_selector/config/semantic_map.yaml'))['exhibits']}
unknown = annotated - known
print('unknown_ids=' + ','.join(sorted(unknown)) if unknown else 'unknown_ids=none')
PY
```

Expected output: `unknown_ids=none`. Any other value is a hard failure: the
loader will reject the file because unknown IDs cannot resolve through
`/sign`.

### 3. No duplicate IDs

```bash
cd /root/robot_ws
python3 - <<'PY'
import yaml
entries = yaml.safe_load(open('src/museum_pointing_selector/config/semantic_map.yaml'))['exhibits']
ids = [e['id'] for e in entries]
print('duplicates=' + ','.join(sorted({i for i in ids if ids.count(i) > 1})) if len(ids) != len(set(ids)) else 'duplicates=none')
PY
```

Expected output: `duplicates=none`.

### 4. Frame field is `map`

```bash
cd /root/robot_ws
python3 - <<'PY'
import yaml
entries = yaml.safe_load(open('src/museum_pointing_selector/config/semantic_map.yaml'))['exhibits']
bad = [e['id'] for e in entries if e.get('frame') != 'map']
print('bad_frames=' + ','.join(bad) if bad else 'bad_frames=none')
PY
```

Expected output: `bad_frames=none`. The loader refuses entries whose frame is
not `map`.

### 5. Runtime reload

Start the selector and confirm it reports the same exhibit count that the
file contains:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch museum_pointing_selector museum_pointing_selector.launch.py
```

In a second terminal, with the selector running, count the debug candidates
the loader logs at startup:

```bash
ros2 topic echo /museum_pointing/debug --once
```

For the richer ranked output, inspect the structured selection topic as well:

```bash
ros2 topic echo /museum_pointing/selection --once
```

The count of `exhibit_id` fields in that one-shot dump should match the
number of entries in `semantic_map.yaml`. If it does not, the loader dropped
one or more entries; re-run checks 1 to 4 against the file on disk.

## Bring-up Sequence

The selector is opt-in. The default `scripts/start_museum_demo.sh`
behavior is unchanged. Setting `MUSEUM_POINTING=1` (using the same
convention as `START_CAMERA=0` and `START_FOLLOWER=1`) tells the demo
wrapper to also start the selector pipeline. The wrapper now forwards
`enable_camera_frame_tf:=true` into
`museum_pointing_selector_full.launch.py` by default so the two narrowly
scoped `static_transform_publisher` nodes close the
`map -> base_footprint -> base_link -> camera_link` gap.

One-command bringup:

```bash
cd /root/robot_ws
source envs.sh
./scripts/start_originbot_navigation.sh     # localization + map TF baseline
MUSEUM_POINTING=1 ./scripts/start_museum_demo.sh
```

When the physical stereo mount is not the default `0 0 0.20` / `0 0 0`,
override the forwarded camera offset with environment variables before
starting the wrapper:

```bash
cd /root/robot_ws
source envs.sh
MUSEUM_POINTING=1 \
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ="0.132 0 0.30" \
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR="0 -30 0" \
./scripts/start_museum_demo.sh
```

Tmux variant (preferred when `tmux` is available). The tmux wrapper now starts
the non-UI pointing stack by default, so the shortest command is simply:

```bash
cd /root/robot_ws
source envs.sh
source install/setup.bash
robot_start_museum_demo_tmux
tmux attach -t museum_demo
```

The tmux default now includes:

- `museum_pointing_selector_full.launch.py`
- `pointing-cam` -> `bash stereo/run_cam.sh`
- `pointing-stereo` -> `bash stereo/run_stereo.sh --use_mipi_cam False ...`
- `pointing-decode` -> ROS JPEG-to-NV12 decode for `/mono2d_input_nv12_image`
- `pointing-mono2d` -> `mono2d_body_detection` on `/mono2d_input_nv12_image`
- `pointing-hand` -> `hand_lmk_detection`
- `pointing-jpeg` window for `/mono2d_input_jpeg`
- `pointing-web` window for the TROS websocket view
- camera TF forwarding with these defaults:
  - `MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ="0.132 0 0.30"`
  - `MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR="0 -30 0"`

To get the old tmux behavior without pointing, disable it explicitly:

```bash
MUSEUM_POINTING=0 robot_start_museum_demo_tmux
```

If you want to override the default tmux startup flags, use the same env-var
style:

```bash
MUSEUM_POINTING_START_STEREO=1 \
MUSEUM_POINTING_START_DETECTOR=1 \
  robot_start_museum_demo_tmux
```

The tmux wrapper now also exposes optional browser/display helpers for the
pointing stack:

```bash
MUSEUM_POINTING=1 \
MUSEUM_POINTING_START_STEREO=1 \
MUSEUM_POINTING_START_JPEG_ENCODER=1 \
MUSEUM_POINTING_START_WEBSOCKET=1 \
MUSEUM_POINTING_ENABLE_WEB_STATUS_BRIDGE=1 \
MUSEUM_POINTING_ENABLE_WEB_SMART_THROTTLE=1 \
  robot_start_museum_demo_tmux
```

This adds tmux windows named `pointing`, `pointing-jpeg`, and `pointing-web`
on top of the normal guide/nav windows. The default websocket route follows the
optimized browser path documented below:

- JPEG image source: `/mono2d_input_jpeg`
- websocket smart topic: `/museum_pointing/web_smart`
- browser status JSON: `pointing_status.json` written by the selector bridge

You can override the forwarded TF bridge the same way as the non-tmux script:

```bash
MUSEUM_POINTING=1 \
MUSEUM_POINTING_ENABLE_CAMERA_FRAME_TF=1 \
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_XYZ="0.132 0 0.30" \
MUSEUM_POINTING_BASE_LINK_TO_CAMERA_LINK_YPR="0 -30 0" \
  robot_start_museum_demo_tmux
```

Additional tmux-only pointing display knobs available on the wrapper:

- `MUSEUM_POINTING_START_CAMERA`
- `MUSEUM_POINTING_START_JPEG_ENCODER`
- `MUSEUM_POINTING_START_JPEG_DECODER`
- `MUSEUM_POINTING_START_WEBSOCKET`
- `MUSEUM_POINTING_WEBSOCKET_IMAGE_TOPIC`
- `MUSEUM_POINTING_WEBSOCKET_SMART_TOPIC`
- `MUSEUM_POINTING_WEBSOCKET_OUTPUT_FPS`
- `MUSEUM_POINTING_CODEC_INPUT_TOPIC`
- `MUSEUM_POINTING_CODEC_OUTPUT_TOPIC`
- `MUSEUM_POINTING_CODEC_INPUT_FPS`
- `MUSEUM_POINTING_CODEC_OUTPUT_FPS`
- `MUSEUM_POINTING_CODEC_DECODE_INPUT_TOPIC`
- `MUSEUM_POINTING_CODEC_DECODE_OUTPUT_TOPIC`
- `MUSEUM_POINTING_CODEC_DECODE_OUTPUT_FPS`

Why `pointing-hand` remains a dedicated tmux window:

- The selector default `perception_topic` is `/hobot_hand_lmk_detection`.
- `pointing-hand` is the process that produces that topic from
  `/hobot_mono2d_body_detection` plus `/StereoNetNode/rectify_left_image`.
- Removing it would leave the selector with no default hand landmark source,
  unless you override `MUSEUM_POINTING_PERCEPTION_TOPIC` to an external producer.

If you want to start the selector by itself, without the full museum
demo, run the selector launch and the static TFs in the same shell:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch museum_pointing_selector museum_pointing_selector.launch.py \
    enable_camera_frame_tf:=true
```

`enable_camera_frame_tf:=true` is the only operator-facing knob that
adds the `base_footprint -> base_link -> camera_link` static TFs. Leave
it at the default `false` when the selector is sharing an existing
navigation session that already publishes those edges.

If you prefer the composed launch directly, `museum_pointing_selector_full.launch.py`
now forwards the same TF bridge args as the inner launch:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch museum_pointing_selector museum_pointing_selector_full.launch.py \
    enable_camera_frame_tf:=true \
    base_link_to_camera_link_xyz:="0.132 0 0.30" \
    base_link_to_camera_link_ypr:="0 -30 0"
```

### Browser debug view: smooth overlay mode

Use this mode for the real browser view. It keeps the base image on the
hardware-encoded `/mono2d_input_jpeg` stream and renders the
`/museum_pointing/debug` banner in the browser, avoiding Python full-frame
JPEG re-encoding.

If you are starting StereoNet manually for this mode, disable the unused
legacy TROS web-image branch so it does not spend CPU on the old `/image_jpeg`
path:

```bash
cd /root/robot_ws
source envs.sh
./stereo/run_stereo.sh \
    --use_mipi_cam False \
    --stereonet_pub_web False \
    --publish_pcd_enabled False \
    --publish_origin_enable False \
    --publish_visual_enabled False \
    --render_perf False
```

These flags keep the selector-required outputs (`/StereoNetNode/rectify_left_image`,
`/StereoNetNode/rectify_left_image/camera_info`, and
`/StereoNetNode/stereonet_depth`) while avoiding extra pointcloud, origin-image,
and legacy visual-web publishing work that is not used by the current browser
overlay path.

Start the selector/status bridge without the legacy baked-JPEG debug image:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch museum_pointing_selector museum_pointing_selector.launch.py \
    enable_camera_frame_tf:=true \
    perception_topic:=/hobot_mono2d_body_detection \
    enable_debug_image:=false \
    enable_web_status_bridge:=true \
    enable_web_smart_throttle:=true \
    web_smart_input_topic:=/hobot_mono2d_body_detection \
    web_smart_output_topic:=/museum_pointing/web_smart \
    web_smart_max_output_fps:=8.0
```

This throttle path now defaults to the lower-overhead C++ package
`museum_pointing_web_throttle`. For a direct A/B against the earlier Python
relay, add:

```bash
web_smart_throttle_package:=museum_pointing_selector \
web_smart_throttle_executable:=web_smart_throttle
```

Start the TROS websocket against the hardware JPEG base image and mono2d smart
topic:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch websocket websocket.launch.py \
    websocket_image_topic:=/mono2d_input_jpeg \
    websocket_image_type:=mjpeg \
    websocket_smart_topic:=/museum_pointing/web_smart \
    websocket_output_fps:=8
```

When you launch the `/mono2d_input_jpeg` encoder manually, keep its output rate
and quality aligned with the browser path so websocket does not build a large
backlog of stale JPEGs:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch hobot_codec hobot_codec_encode.launch.py \
    codec_channel:=0 \
    codec_in_mode:=ros \
    codec_in_format:=nv12 \
    codec_out_mode:=ros \
    codec_out_format:=jpeg \
    codec_sub_topic:=/StereoNetNode/rectify_left_image \
    codec_pub_topic:=/mono2d_input_jpeg \
    codec_jpg_quality:=60.0 \
    codec_input_framerate:=15 \
    codec_output_framerate:=8
```

Open or hard-refresh the TogetheROS browser page after restarting websocket.
The page polls
`/opt/tros/humble/lib/websocket/webservice/html/TogetheROS/pointing_status.json`,
which is written by `pointing_status_file_bridge`. Add
`?pointing_status=0` to the page URL to disable only the browser-side pointing
banner, or `?pointing_status_url=./other_status.json` to test a different
status file. The browser status fetch now polls every `500 ms`, which lowers
steady-state overhead without changing the visible pointing states. On the ROS
side, the selector now also coalesces stable `/museum_pointing/debug` publishes
to the same `0.5 s` cadence while still publishing immediately on visible state
changes such as `TF_FAILURE -> NO_RESULT -> CANDIDATE`. The optional
`web_smart_throttle` relay keeps websocket smart overlays on the latest mono2d
sample while capping the browser-only smart stream to match the JPEG image path,
which prevents the installed websocket node from building a large smart-message
backlog.

Important recovery note: do **not** use a blanket kill for all
`tf2_ros/static_transform_publisher` processes when restarting navigation.
`scripts/stop_originbot_navigation.sh` is now scoped to stop only the
navigation-owned `base_footprint_to_laser_link` publisher so the
museum-pointing `base_footprint -> base_link -> camera_link` bridge is not
accidentally torn down.

Rollback to the legacy baked-JPEG banner route only when debugging the browser
overlay itself:

```bash
cd /root/robot_ws
source envs.sh
ros2 launch museum_pointing_selector museum_pointing_selector.launch.py \
    enable_camera_frame_tf:=true \
    perception_topic:=/hobot_mono2d_body_detection \
    enable_debug_image:=true \
    debug_image_publish_raw:=false \
    debug_image_publish_jpeg:=true \
    debug_image_jpeg_quality:=50 \
    debug_image_jpeg_scale:=1.0 \
    debug_image_max_output_fps:=4.0
```

Then point websocket back at `/museum_pointing/debug_image_jpeg`.

To opt out entirely, leave `MUSEUM_POINTING` unset and run the legacy
`robot_start_museum_demo` command. The selector never starts, and the
existing museum explanation flow is byte-for-byte unchanged.

## Verification Commands

Run the focused deterministic test suite for the five pure-Python logic
modules plus the annotation loader and the TF validator. This is the
command the test-after task (task 14) uses:

```bash
cd /root/robot_ws
source envs.sh
cd src/museum_pointing_selector && python3 -m pytest test/ -p no:anyio
```

The recorded pass count and per-class result are stored in
`/root/robot_ws/.omo/evidence/task-14-test-run.txt`; failure-path
coverage (no-result, TF-unavailable, transient-candidate suppression)
is recorded in `/root/robot_ws/.omo/evidence/task-14-failure-coverage.txt`.

The full per-task evidence trail for this feature:

```text
/root/robot_ws/.omo/evidence/task-1-stereo-contract.txt        (stereo topic contract)
/root/robot_ws/.omo/evidence/task-1-tf-gap.txt                 (TF prerequisite gap)
/root/robot_ws/.omo/evidence/task-2-schema-parse.txt           (annotation schema parses)
/root/robot_ws/.omo/evidence/task-2-invalid-reject.txt         (validator rejects bad input)
/root/robot_ws/.omo/evidence/task-3-build.txt                  (colcon build of selector)
/root/robot_ws/.omo/evidence/task-3-pycompile.txt              (py_compile on new modules)
/root/robot_ws/.omo/evidence/task-3-show-args.txt              (launch --show-args)
/root/robot_ws/.omo/evidence/task-4-runbook-check.txt          (draft runbook completeness)
/root/robot_ws/.omo/evidence/task-4-storage-contract.txt       (annotation storage path)
/root/robot_ws/.omo/evidence/task-5-valid-load.txt             (valid semantic-map loads)
/root/robot_ws/.omo/evidence/task-5-invalid-load.txt           (invalid semantic-map rejected)
/root/robot_ws/.omo/evidence/task-6-nominal-ray.txt            (nominal arm-ray geometry)
/root/robot_ws/.omo/evidence/task-6-fallback-ray.txt           (partial-joint fallback)
/root/robot_ws/.omo/evidence/task-7-debug-hit.txt              (debug HIT publish)
/root/robot_ws/.omo/evidence/task-7-debug-no-result.txt         (debug NO_RESULT publish)
/root/robot_ws/.omo/evidence/task-7-debug-all-states.txt       (all debug states covered)
/root/robot_ws/.omo/evidence/task-8-show-args.txt             (integrated launch args)
/root/robot_ws/.omo/evidence/task-8-detector-default.txt       (reuse-first detector default)
/root/robot_ws/.omo/evidence/task-9-tf-status.txt              (TF validation: missing + wired)
/root/robot_ws/.omo/evidence/task-9-debug-tf-fail.txt          (debug TF_FAILURE, /sign silent)
/root/robot_ws/.omo/evidence/task-10-resolve-hit.txt           (fusion resolves synthetic hit)
/root/robot_ws/.omo/evidence/task-10-missing-depth.txt         (missing-depth fallback)
/root/robot_ws/.omo/evidence/task-11-forward-hit.txt          (gated /sign forward)
/root/robot_ws/.omo/evidence/task-11-suppress-transient.txt    (gating suppresses transient)
/root/robot_ws/.omo/evidence/task-12-save-annotation.txt       (annotation save round trip)
/root/robot_ws/.omo/evidence/task-12-update-annotation.txt     (annotation update safety)
/root/robot_ws/.omo/evidence/task-14-test-run.txt              (focused test suite pass count)
/root/robot_ws/.omo/evidence/task-15-doc-check.txt            (this runbook + spec + memory exist)
/root/robot_ws/.omo/evidence/task-15-memory-check.txt          (memory captures TF/detector/stereo)
```

Standalone static checks for a code change:

```bash
cd /root/robot_ws
source envs.sh
python3 -m py_compile \
  src/museum_pointing_selector/museum_pointing_selector/annotation_loader.py \
  src/museum_pointing_selector/museum_pointing_selector/semantic_map_validator.py \
  src/museum_pointing_selector/museum_pointing_selector/geometry.py \
  src/museum_pointing_selector/museum_pointing_selector/fusion.py \
  src/museum_pointing_selector/museum_pointing_selector/stability_gate.py \
  src/museum_pointing_selector/museum_pointing_selector/pointing_debug_state.py \
  src/museum_pointing_selector/museum_pointing_selector/tf_validation.py \
  src/museum_pointing_selector/museum_pointing_selector/museum_pointing_selector_node.py \
  src/museum_pointing_selector/museum_pointing_selector/pointing_status_file_bridge_node.py
colcon build --packages-select museum_pointing_selector
ros2 launch museum_pointing_selector museum_pointing_selector.launch.py --show-args
node --check /opt/tros/humble/lib/websocket/webservice/html/TogetheROS/main.js
node --check /opt/tros/humble/lib/websocket/webservice/html/TogetheROS/render.js
```

Live RViz direction-debug topic:

```bash
cd /root/robot_ws
source envs.sh
ros2 topic echo /museum_pointing/debug_markers
```

The selector now publishes a live `visualization_msgs/msg/MarkerArray`
on `/museum_pointing/debug_markers` in `map` frame:

- green arrow = resolved pointing candidate (`CANDIDATE`)
- orange arrow = valid lifted ray but `no_exhibit_hit`
- blue sphere = current detected pointing-origin position in `map`
- white `person` label = text marker above the same debug position
- no arrow = `arm_withdrawn`, `no_joints`, or `TF_FAILURE`

`/root/robot_ws/src/originbot_navigation/config/vp100_slam.rviz` now
includes a `PointingDebugMarkers` display bound to this topic. Restart
RViz (or open a new RViz with that config) if the display was already
open before this change landed.

Current frame default for the pointing pipeline is `camera_optical_frame`.
This matches the stereo deprojection math used by the selector. If you test an
older runtime or a custom launch that still uses `camera_link`, expect person
position and pointing direction to look mirrored or rotated in RViz.

The runtime harnesses from task 9 (no robot required) are also part of
verification:

```bash
cd /root/robot_ws
source envs.sh
python3 -m museum_pointing_selector.check_tf_validation \
    --evidence-dir /root/robot_ws/.omo/evidence
python3 -m museum_pointing_selector.check_debug_tf_fail \
    --evidence-dir /root/robot_ws/.omo/evidence
```

## Known Gaps and Follow-ups

- **`map -> camera_link` is a TF prerequisite, not a free dependency.**
  The chain was incomplete in the current robot_ws code; the missing
  edges are `base_footprint -> base_link` and
  `base_link -> camera_link`. See
  `/root/robot_ws/.omo/evidence/task-1-tf-gap.txt` for the original gap
  analysis and
  `docs/project_memory/2026-06-07-museum-pointing-tf-validation.md`
  for the runtime fix. The selector launch closes both edges with two
  static `tf2_ros` `static_transform_publisher` nodes guarded by
  `enable_camera_frame_tf` (default `false`). The default
  `base_link -> camera_link` offset is `0 0 0.20` with identity YPR;
  override `base_link_to_camera_link_xyz` and
  `base_link_to_camera_link_ypr` at launch time when the physical
  stereo mount does not match.
- **The current stereo mount is upright.** Local stereo scripts default to
  `rotation=0.0` / `cal_rotation=0.0` in `stereo/run_cam.sh` and
  `mipi_rotation=0.0` in `stereo/run_stereo.sh`. Do not use the vendor
  `r90` presets unless the stereo module is physically mounted sideways.
- **`stereo/run_cam.sh` follows a vendor-supported dual-camera launch.** The
  split pipeline now uses the TROS `mipi_cam_dual_channel.launch.py` entry with
  a locally verified `640x352` primary stream plus `1920x1080` sub stream,
  instead of a thinner raw `ros2 run mipi_cam` wrapper. If `run_cam.sh` cannot
  publish `/image_combine_raw`, stop there and debug the MIPI bringup before
  starting `run_stereo.sh --use_mipi_cam False`.
- **The v1 detector chain is reuse-first.** The selector subscribes to
  `/hobot_hand_lmk_detection` from the TROS
  `hand_lmk_detection` stack
  (`/opt/tros/humble/share/hand_lmk_detection/launch/hand_lmk_detection.launch.py`).
  Introducing a custom detector stack would require a new task and a
  new evidence file; it is not in scope for v1. The plan guardrail
  requires reuse-first, and the launch default is set accordingly.
- **TF failure must not silently publish to `/sign`.**
  `tf_validation.validate_map_to_camera_link` runs at init and on a
  periodic re-check timer. While the chain is unavailable the
  selector emits a `PointingDebugState` of kind `TF_FAILURE` on
  `/museum_pointing/debug` and the stability gate refuses to forward
  any hit. Operators must see the explicit `TF_FAILURE` state in the
  debug topic before assuming the chain is healthy.
- **v1 is stationary-robot only.** Motion-aware ray extrapolation and
  re-validation of the stability gate on a moving base are out of
  scope. The selector is opt-in (`MUSEUM_POINTING=1`) and is intended
  for the museum's stationary demo pose.

## Stop and Clean Up

Stop the selector with `Ctrl-C` in its terminal. Stop stereo and navigation
in the reverse order they were started:

```bash
cd /root/robot_ws
source envs.sh
./scripts/stop_originbot_navigation.sh
```

Then stop the stereo bringup process started by `stereo/run_stereo.sh` the
same way.

The annotation file itself does not need any cleanup. It stays in the
workspace, version-controlled, and is the input the next selector start will
load.

## Related Runbooks

```text
docs/runbooks/originbot_slam.md                    map and TF baseline
docs/runbooks/run_museum_guide.md                  downstream /sign explanation flow
docs/superpowers/specs/2026-06-07-stereo-pointing-museum-guide-design.md
docs/project_memory/2026-06-07-stereo-pointing-museum-guide.md
docs/project_memory/2026-06-07-museum-pointing-tf-validation.md
```
