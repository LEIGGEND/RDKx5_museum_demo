# Museum Pointing Selector GUI Runbook

This runbook covers the operator workflow for the standalone `Tkinter`
annotator that complements the `museum_pointing_selector` CLI runbook:
launching the GUI, loading the museum map, picking an exhibit, drawing
a region or placing a pose, applying an optional yaw, staging edits in
memory, saving them to the package semantic map, reloading the file to
confirm the validator accepted it, and recovering when validation
fails or the on-disk file changes underneath the operator.

The GUI package, its `console_scripts` entry point, the staged state
model, the validator/atomic-write bridge, and the data adapters are
all in place as of 2026-06-07. This runbook is the operator-facing
entry point for the **visual** path; the text-only CLI path is still
documented at:

```text
docs/runbooks/run_museum_pointing_selector.md
```

The design and module-boundary details live in:

```text
src/museum_pointing_selector_gui/LAYOUT.md
docs/project_memory/2026-06-07-museum-pointing-gui.md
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

## When to use GUI vs CLI

Both tools write to the same
`/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml`
through the same `semantic_map_validator` and the same
temp-file-then-`os.replace` atomic-write contract. The two paths are
**additive**, not exclusive. Choose by what the operator needs to do:

| Operator need                                                            | Recommended path                  |
|--------------------------------------------------------------------------|-----------------------------------|
| First-time bulk capture, scripted batch capture, headless / no display  | **CLI**: `scripts/museum_pointing_annotate.py` |
| Picking the right spot on the museum map by eye                          | **GUI**: `museum_annotator_gui`    |
| Dragging a region rectangle, fine-tuning its bounds, dragging to move   | **GUI**                           |
| Click-to-place a pose and edit yaw numerically afterwards                | **GUI**                           |
| Editing exhibit **content** (greeting text, exhibit file path, etc.)    | **Neither.** That lives in `src/museum_guide/config/museum_guide.yaml` and is out of scope for both tools |
| Editing the map itself (`.pgm`, `museum_map.yaml`)                       | **Neither.** That is a SLAM / nav operation; see `docs/runbooks/originbot_slam.md` |

The GUI does **not** edit `museum_guide.yaml`. The exhibit-ID dropdown
in the sidebar is populated from
`museum_guide.ros__parameters.exhibit_ids` and is `state="readonly"`;
unknown IDs are rejected before they reach staged state. The GUI's
only write target is the semantic map file. The two workflows
(annotation geometry vs. exhibit content) are intentionally
separated.

The current GUI also exposes two operator-side ROS actions that do not
change files:

- **Locate Self** — triggers the AMCL global-localization helper and
  shows the resulting robot pose on the map.
- **Go To Exhibit** — sends a Nav2 `NavigateToPose` goal for the pose
  attached to the currently selected exhibit.
- **Cancel Navigation** — terminates the current GUI-issued Nav2 CLI
  request while preserving the rest of the GUI session.

Coexistence rules when running both:

- The GUI is an **operator-only** tool. It does **not** start the
  navigation stack, the museum UI, the stereo bringup, or the
  pointing-selector node. `scripts/start_museum_demo.sh` and
  `scripts/start_museum_demo_tmux.sh` continue to launch the live
  museum runtime without referencing the GUI package.
- The GUI must be run on a workstation with a graphical desktop (the
  RDK X5 desktop, or a desktop session that exports `DISPLAY`). For
  headless smoke tests use `xvfb-run`.
- Last writer wins on a per-file basis. If the CLI script and the
  GUI are pointed at the same file in the same window, the second
  writer overwrites the first; the GUI's staged-state conflict
  detection catches the case where the on-disk file was changed
  after the GUI loaded it (see "Reload and conflict resolution"
  below).

## Prerequisites

### Package availability

The GUI lives in the `museum_pointing_selector_gui` package. Verify
the package source tree before doing anything else:

```bash
test -d /root/robot_ws/src/museum_pointing_selector_gui
test -f /root/robot_ws/src/museum_pointing_selector_gui/package.xml
test -f /root/robot_ws/src/museum_pointing_selector_gui/setup.py
test -f /root/robot_ws/src/museum_pointing_selector_gui/LAYOUT.md
```

The GUI consumes (but does not import the runtime node of) the
selector package:

```bash
test -d /root/robot_ws/src/museum_pointing_selector
test -f /root/robot_ws/src/museum_pointing_selector/package.xml
test -f /root/robot_ws/src/museum_pointing_selector/setup.py
test -f /root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml
test -f /root/robot_ws/src/museum_pointing_selector/config/semantic_map.schema.yaml
```

### Build the GUI and the selector

The GUI's `write_bridge` and `data_adapters` import
`museum_pointing_selector.annotation_loader` and
`museum_pointing_selector.semantic_map_validator`. Both packages must
be built into the isolated install layout before the GUI is launched
interactively (tests run from a sys.path bootstrap, but the installed
console script depends on the colcon install):

```bash
cd /root/robot_ws
source envs.sh
colcon build --packages-select museum_pointing_selector museum_pointing_selector_gui
```

### Map files the GUI reads

The GUI loads the museum map metadata and image, plus the exhibit
catalog, from three existing files. None of them are modified by the
GUI:

```text
/root/robot_ws/src/originbot_navigation/maps/museum_map_v2.yaml   (default read-only: image path, resolution, origin)
/root/robot_ws/src/originbot_navigation/maps/museum_map_v2.pgm    (default read-only: the map image)
/root/robot_ws/src/museum_guide/config/museum_guide.yaml       (read-only: exhibit_ids)
/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml     (legacy museum_map annotations)
/root/robot_ws/src/museum_pointing_selector/config/semantic_map_museum_map_v2.yaml     (default v2 read+write annotations)
/root/robot_ws/src/museum_pointing_selector/config/semantic_map.schema.yaml (read-only: validator schema)
```

The default map yaml path is
`museum_pointing_selector_gui.data_adapters.map_adapter.DEFAULT_MAP_YAML`;
the default catalog path is
`museum_pointing_selector_gui.data_adapters.catalog_adapter.DEFAULT_CATALOG_YAML`;
the legacy base semantic map path is
`museum_pointing_selector_gui.data_adapters.semantic_map_adapter.DEFAULT_SEMANTIC_MAP_YAML`.
At runtime, the GUI now derives one annotation YAML per selected map.

### Display requirement

The GUI requires a graphical desktop. The console script checks
`DISPLAY` and exits with code `1` if it is unset. For headless smoke
tests, run under `xvfb-run`:

```bash
test -n "$DISPLAY" && echo "DISPLAY ok: $DISPLAY" || echo "DISPLAY unset (headless)"
```

## Launch

### Standard launch (graphical desktop)

```bash
cd /root/robot_ws
source envs.sh
ros2 run museum_pointing_selector_gui museum_annotator_gui
```

The console-script name is **`museum_annotator_gui`** (declared in
`src/museum_pointing_selector_gui/setup.py` -> `entry_points`). The
package is `museum_pointing_selector_gui`; the binary is
`museum_annotator_gui`. The LAYOUT.md Task 1 sketch listed a same-
named binary; the actual installed name is `museum_annotator_gui`,
backed by `museum_pointing_selector_gui.app:main`.

Confirm the binary is on the install path:

```bash
test -x /root/robot_ws/install/museum_pointing_selector_gui/lib/museum_pointing_selector_gui/museum_annotator_gui
ros2 pkg executables museum_pointing_selector_gui
```

Expected:

```text
museum_pointing_selector_gui museum_annotator_gui
```

### Direct module form (used by the test harness)

```bash
cd /root/robot_ws
source envs.sh
python3 -m museum_pointing_selector_gui
```

The `__main__.py` shim is the same entry as the console script. Tests
and the headless evidence harness in
`src/museum_pointing_selector_gui/tests/run_gui_shell_evidence.py`
use this form so they can swap the dialog wrapper and inject mock
state without touching the real `tk.Tk` lifecycle.

### Headless smoke test

When the operator workstation has no `DISPLAY`, or to validate a
build without a real window:

```bash
cd /root/robot_ws
source envs.sh
xvfb-run -a ros2 run museum_pointing_selector_gui museum_annotator_gui
```

The scaffold exits after ~100 ms (`root.after(100, root.destroy)`);
production use replaces the scaffold with `AnnotationApp` from
`museum_pointing_selector_gui.gui_shell`.

### Verify the GUI did not start the live runtime

The GUI is decoupled from `scripts/start_museum_demo.sh`. Confirm no
museum, navigation, or selector processes were started by the GUI
launch:

```bash
ros2 node list 2>/dev/null | grep -E '/museum_pointing_selector|/museum_ui|/originbot_navigation' \
    || echo "no museum-runtime nodes started (expected)"
```

If anything matches, the GUI launch accidentally pulled in a runtime
node -- that is a regression; stop the GUI and inspect
`scripts/start_museum_demo.sh` / the launch files.

## Map loading

The GUI loads three things on open: the map metadata, the map image,
and the exhibit catalog. The map is shown in the canvas pane; the
catalog populates the sidebar dropdown. The semantic map is loaded by
the staged state into in-memory originals (for conflict detection)
and staged snapshots (for the operator's edits).

```bash
test -f /root/robot_ws/src/originbot_navigation/maps/museum_map_v2.yaml
test -f /root/robot_ws/src/originbot_navigation/maps/museum_map_v2.pgm
test -f /root/robot_ws/src/museum_guide/config/museum_guide.yaml
test -f /root/robot_ws/src/museum_pointing_selector/config/semantic_map_museum_map_v2.yaml
```

If any of these are missing the GUI surfaces the adapter error in the
sidebar status label; the canvas stays empty. Fix the missing file
and press **Reload** to retry.

The sidebar now includes a `Map` section:

1. Pick a discovered `museum_map*.yaml` from the dropdown.
2. Click **Load Map**.
3. The canvas reloads against that map immediately.
4. The GUI also switches to that map's matching annotation YAML automatically.

By default, the GUI starts on `museum_map_v2.yaml`.
The default v2 annotation file is `semantic_map_museum_map_v2.yaml`.

## Locate and navigate

When Nav2 is already running, the sidebar supports a basic operator
navigation loop without leaving the annotator:

1. Click **Locate Self** and wait for the `Robot pose: ...` line to show
   a localized map pose.
2. Pick the exhibit target from the existing exhibit dropdown.
3. Click **Go To Exhibit**.
4. Watch the `Navigation: ...` line for action-server wait, goal accepted,
   distance remaining, recoveries, and final success or failure.
5. If you need to stop the current GUI-issued request, click
   **Cancel Navigation** and wait for the status line to confirm the
   cancellation.

`Go To Exhibit` uses the currently staged exhibit pose from
the annotation YAML currently bound to the selected map, so unsaved pose adjustments in the GUI are used
immediately. The current museum setup has three annotated exhibit
targets in the semantic map.

`Cancel Navigation` only stops the current CLI request started from this
GUI session. It does not stop Nav2 itself and it does not modify the
annotated exhibit pose.

This button only sends the Nav2 goal. It does not start the navigation
stack for you. Bring Nav2 up first:

```bash
cd /root/robot_ws
source envs.sh
/root/robot_ws/scripts/start_originbot_navigation.sh
```

## Exhibit selection

The sidebar's `Exhibit ID` combobox is populated from
`museum_guide.ros__parameters.exhibit_ids` and built with
`state="readonly"`. The only writable surface for the exhibit ID is
the operator's pick from the dropdown. The current known IDs are:

```text
exhibit_001
exhibit_002
exhibit_003
```

To add a new exhibit to the dropdown, edit
`src/museum_guide/config/museum_guide.yaml` and append the new ID
under `museum_guide.ros__parameters.exhibit_ids`, then press
**Reload** in the GUI. The GUI never writes to that file.

Sanity-check the catalog against the YAML:

```bash
cd /root/robot_ws
python3 - <<'PY'
import yaml
guide = yaml.safe_load(open('src/museum_guide/config/museum_guide.yaml'))
ids = guide['museum_guide']['ros__parameters']['exhibit_ids']
print('catalog_ids=' + ','.join(ids))
PY
```

Expected output ends with:

```text
catalog_ids=exhibit_001,exhibit_002,exhibit_003
```

## Staged edit model (in-memory)

Edits made through the GUI do not touch the file until **Save** is
clicked. While you work, the sidebar shows the dirty indicator
`Unsaved changes` whenever the staged exhibits differ from the
on-disk snapshot. This is the only state the operator has to keep in
mind:

- **Clean** -- the staged list matches what was on disk at load
  time. Safe to close, safe to reload.
- **Unsaved changes** -- the staged list differs from the disk
  snapshot. **Save** will write; **Reload** will prompt to discard.
- **External change detected** -- the on-disk file was modified
  since the GUI loaded it (mtime or sha256 differ). **Save** will
  warn before overwriting.

The on-disk file the GUI edits depends on the selected map. Examples:

```text
/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml
/root/robot_ws/src/museum_pointing_selector/config/semantic_map_museum_map_v2.yaml
```

The naming rule is `semantic_map_<mapstem>.yaml`, except the legacy
`museum_map.yaml` keeps using `semantic_map.yaml` for backward
compatibility. No other file is written.

## Region tool (left-drag)

Select `Region` in the `Tool mode` radio buttons on the sidebar.
With an exhibit picked, **left-drag** on the canvas to draw a
rectangle for that exhibit:

- A press-and-release without enough motion (under
  `DRAG_THRESHOLD_PX = 3` canvas pixels) is treated as a click, not
  a drag, and does not create a region.
- A drag on **empty** canvas stages a brand-new region for the
  exhibit currently in the dropdown.
- A drag on an **existing** region translates (moves) that region.
  The live preview is rendered during the drag; the move is
  committed to staged state on mouse-up.
- A click on an existing region selects that exhibit in the staged
  state so subsequent edits land on the right entry.
- The schema requires `x_min <= x_max` and `y_min <= y_max`; the
  drag normalises the bounds automatically.
- `<Delete>` or `<BackSpace>` removes the selected exhibit from the
  staged list. In v1 "delete the region" is equivalent to "delete
  the exhibit" because the schema requires either a `pose` or a
  `region` per entry, and stripping only the `region` key would
  leave an entry the validator rejects on save.

## Pose tool (click to place, optional yaw)

Select `Pose` in the `Tool mode` radio buttons. The pose editor
appears in the sidebar with a `Yaw (rad)` entry and `Apply` /
`Delete` buttons.

1. Pick the exhibit in the dropdown.
2. **Click** the canvas at the exhibit's centre. The pixel is
   converted to world frame (`map`) and a fresh `pose = {x, y,
   yaw?}` is staged.
3. (Optional) Enter a yaw in radians and click **Apply** to re-stage
   the same pose with the new yaw. Blank yaw means "no `yaw` key
   in the staged pose".
4. `<Delete>` on the canvas, or **Delete** in the pose editor,
   removes the exhibit from the staged list.

The pose dict is exactly `{"x": float, "y": float}` with an optional
`"yaw": float`, matching `pose_schema` in
`semantic_map.schema.yaml`. There is no canvas drag for rotation in
v1; the numeric entry is the only yaw edit path.

## Yaw sidebar

The yaw entry is a single `ttk.Entry` in the pose editor widget:

- Blank or whitespace-only -> the staged pose has no `yaw` key.
- Any non-finite value is treated as blank.
- The value is interpreted in **radians**, matching the existing
  entries in `semantic_map.yaml` (e.g. `1.5708`, `3.1415`).
- **Apply** re-stages the existing pose with the current yaw value
  without moving `x` / `y`. Use this to fix a yaw without
  re-clicking the canvas.
- The widget does not validate against the schema on every
  keystroke. The validation step happens in `WriteBridge.save`; a
  bad yaw only blocks the save, the staged edit is kept.

## Save

Click **Save** in the sidebar to write the staged exhibits to
`/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml`.

The save flow:

1. Re-read the on-disk file to recover the top-level YAML keys
   (`schema_version`, `bounds`, `map_source`, ...). Only the
   `exhibits` field is replaced.
2. Write the new document to a temp file in the same directory.
3. Run `validate_semantic_map_file` on the temp file. On any
   validator error the temp file is removed, the staged state is
   left intact, and a modal error dialog lists the errors.
4. On validator success, `os.replace` the temp file onto the
   target path and refresh the on-disk snapshot (`mtime` +
   `sha256`) on the staged state.

A successful save flips the sidebar to **Clean**. A failed save
leaves the sidebar **Unsaved changes** and writes the validation
errors to the status label; the operator can fix and retry.

## Reload

Click **Reload** to discard staged edits and re-read
`semantic_map.yaml` from disk. When the state is dirty, a
"Discard staged edits?" confirmation is shown; the operator can
cancel to keep their work.

Reload is the right choice when:

- the on-disk file was changed by someone else (CLI script, another
  operator) and you want to start over from the new truth;
- the staged edits turned out to be wrong and you want to throw
  them away;
- the validator error is opaque and you want to start from a
  known-good file.

Reload is **not** a substitute for save. It only refreshes staged
state from disk; it does not write.

## Reset to a known-good file

When the on-disk `semantic_map.yaml` is malformed and even Reload
fails (validator rejects the on-disk file), restore from `git`:

```bash
cd /root/robot_ws
git status src/museum_pointing_selector/config/semantic_map.yaml
git diff src/museum_pointing_selector/config/semantic_map.yaml
git checkout -- src/museum_pointing_selector/config/semantic_map.yaml
```

Then close and reopen the GUI, or press **Reload**. The staged
state is reset to the last `git`-clean version of the file.

## Reload and conflict resolution

`AnnotationState.has_conflict()` is checked on every **Save** and
is what powers the "external change detected" warning. A conflict
fires when the on-disk `mtime` or `sha256` differs from the
snapshot taken at load time.

Triggering a conflict for the audit:

```bash
cd /root/robot_ws
# Snapshot the current on-disk identity.
stat -c '%Y' src/museum_pointing_selector/config/semantic_map.yaml
sha256sum src/museum_pointing_selector/config/semantic_map.yaml
# Touch the file. The mtime changes; the GUI's next save will warn.
touch src/museum_pointing_selector/config/semantic_map.yaml
# Restore the original to leave the file in a clean state.
git checkout -- src/museum_pointing_selector/config/semantic_map.yaml
```

Behaviour in the GUI:

- The save button still works; on **Save** with a conflict the
  operator gets a Yes/No dialog: "Saving will overwrite the
  external changes. Continue?". **No** aborts; **Yes** proceeds
  with the atomic write.
- The reload button, when dirty, gets a separate
  "Discard staged edits?" prompt before the file is re-read.
- After a successful save or reload the on-disk snapshot is
  refreshed and the conflict flag flips back to False.

The conflict-detection test that backs this contract is at:

```text
/root/robot_ws/src/museum_pointing_selector_gui/tests/test_write_bridge.py
/root/robot_ws/.omo/evidence/task-4-staged/conflict-detection.txt
```

## Close with dirty staged edits

Closing the window with the X button while the state is dirty
prompts with a three-way `askyesnocancel` dialog:

- **Yes**    -- discard staged edits and close the window.
- **No**     -- save first, then close on a successful save. If the
  save fails (validator error, write error) the window stays open
  so the operator can read the error and retry.
- **Cancel** -- keep the window open; the staged edits are kept.

When the state is **Clean** the window closes immediately, no
prompt.

The contract is implemented in
`museum_pointing_selector_gui.gui_shell.AnnotationApp._on_close`
and exercised by the headless evidence harness at
`src/museum_pointing_selector_gui/tests/run_gui_shell_evidence.py`.

## Verification Commands

Run the focused test suite for the GUI package. This is the same
command the package's own CI / runbook use:

```bash
cd /root/robot_ws
source envs.sh
cd src/museum_pointing_selector_gui && python3 -m pytest test/ -p no:anyio
```

Smoke-test the headless GUI shell with the same harness the task
evidence uses:

```bash
cd /root/robot_ws
source envs.sh
xvfb-run python3 src/museum_pointing_selector_gui/tests/run_gui_shell_evidence.py
```

Standalone static checks for a code change to the GUI:

```bash
cd /root/robot_ws
source envs.sh
python3 -m py_compile \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/app.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/gui_shell.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/sidebar.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/canvas_renderer.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/region_tool.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/pose_tool.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/write_bridge.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/staged_state/model.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/map_loader.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/data_adapters/catalog_adapter.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/data_adapters/map_adapter.py \
  src/museum_pointing_selector_gui/museum_pointing_selector_gui/data_adapters/semantic_map_adapter.py
colcon build --packages-select museum_pointing_selector museum_pointing_selector_gui
ros2 pkg executables museum_pointing_selector_gui
```

The GUI's write bridge reuses the selector's validator. Confirm
the validator is wired the same way as the CLI runbook:

```bash
cd /root/robot_ws
python3 -c "import yaml; print(len(yaml.safe_load(open('src/museum_pointing_selector/config/semantic_map.yaml'))))"
python3 - <<'PY'
import yaml
guide = yaml.safe_load(open('src/museum_guide/config/museum_guide.yaml'))
known = set(guide['museum_guide']['ros__parameters']['exhibit_ids'])
annotated = {e['id'] for e in yaml.safe_load(open('src/museum_pointing_selector/config/semantic_map.yaml'))['exhibits']}
unknown = annotated - known
print('unknown_ids=' + ','.join(sorted(unknown)) if unknown else 'unknown_ids=none')
PY
```

Expected output ends with `unknown_ids=none`. The full per-task
evidence trail for this feature is recorded under
`/root/robot_ws/.omo/evidence/task-1-boundary/`,
`task-2-scaffold/`, `task-3-adapters/`, `task-4-staged/`,
`task-5-map/`, `task-6-canvas/`, `task-7-sidebar/`, `task-8-save/`,
`task-9-region/`, `task-10-pose/`, plus the runbook audit at
`task-14-docs/`.

## Failure Recovery

| Symptom                                                            | Likely cause                                              | Recovery                                                                                                                                                                |
|--------------------------------------------------------------------|-----------------------------------------------------------|--------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `DISPLAY` warning, exit code 1                                     | No graphical desktop                                      | `xvfb-run -a ros2 run museum_pointing_selector_gui museum_annotator_gui` or run from the RDK X5 desktop session.                                                        |
| Sidebar stays empty, canvas blank                                  | Missing or unreadable map / catalog file                 | `test -f /root/robot_ws/src/originbot_navigation/maps/museum_map.{yaml,pgm}`; `test -f /root/robot_ws/src/museum_guide/config/museum_guide.yaml`. Fix, then **Reload**.   |
| Save dialog: validator errors                                      | Staged doc is missing required keys, bad frame, etc.      | Read the errors in the dialog/sidebar, fix the staged doc (re-drag region, re-click pose, edit yaw), and **Save** again. The staged state is kept on validator failure. |
| Save dialog: temp-file / rename error                              | Permission or filesystem issue                           | Check that the workspace is on a writable filesystem and that no other process holds the target file open. The atomic temp file is cleaned up on failure.            |
| Reload shows "Discard staged edits?" but the operator said No       | Expected                                                 | Cancel keeps the staged edits. **Save** to commit, **Reload** again to discard.                                                                                          |
| On-disk file was edited out-of-band; conflict warning on save      | CLI or another editor touched `semantic_map.yaml`        | Decide: **Yes** to overwrite with the GUI's staged list, **Reload** to discard staged edits and pick up the external change, or cancel and reconcile by hand.        |
| Window close prompt with three buttons                              | State is dirty                                           | **Yes** discards, **No** saves then closes, **Cancel** keeps the window open.                                                                                          |
| `museum_annotator_gui: command not found`                          | Console script not on PATH                                | `source /root/robot_ws/install/setup.bash` (or `source envs.sh` then rebuild the package).                                                                              |
| `ros2 run museum_pointing_selector_gui` aborts because the package was not built | Missing install overlay                       | `colcon build --packages-select museum_pointing_selector_gui museum_pointing_selector` from `/root/robot_ws` after `source envs.sh`.                                    |
| `ModuleNotFoundError: museum_pointing_selector` from the GUI         | Selector package not built / not installed               | `colcon build --packages-select museum_pointing_selector` and re-source `install/setup.bash`.                                                                            |
| Validator rejects the on-disk file on Reload                       | Malformed YAML on disk, e.g. corrupt manual edit          | `git diff src/museum_pointing_selector/config/semantic_map.yaml` then `git checkout -- src/museum_pointing_selector/config/semantic_map.yaml`, close and reopen the GUI. |

## Stop and Clean Up

Stop the GUI with the window X button (handled by `_on_close`) or
with `Ctrl-C` in its terminal. The GUI is a single `tk.Tk` process;
it does not own any background threads, ROS nodes, or file handles
beyond the temp file used by `WriteBridge.save`, which is
`os.replace`d into place or removed on failure.

The annotation file itself does not need any cleanup. It stays in
the workspace, version-controlled, and is the input the next GUI or
CLI capture session will load.

## Related Runbooks and Docs

```text
docs/runbooks/run_museum_pointing_selector.md              CLI path (text-only)
docs/runbooks/run_museum_guide.md                          downstream /sign explanation flow
docs/runbooks/originbot_slam.md                            map and TF baseline
src/museum_pointing_selector_gui/LAYOUT.md                 package boundary, entry point name
src/museum_pointing_selector_gui/setup.py                  console_scripts -> museum_annotator_gui
docs/superpowers/specs/2026-06-07-stereo-pointing-museum-guide-design.md
docs/project_memory/2026-06-07-stereo-pointing-museum-guide.md
docs/project_memory/2026-06-07-museum-pointing-tf-validation.md
docs/project_memory/2026-06-07-museum-pointing-gui.md
```
