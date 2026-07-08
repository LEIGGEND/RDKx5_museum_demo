# `museum_pointing_selector_gui` — Package Layout

This document fixes the **package, entry point, and module boundaries** for the
standalone `Tkinter` annotation tool that complements
`museum_pointing_selector`. It is the Task 1 deliverable: a layout decision,
not an implementation. No Python code, `setup.py`, or `package.xml` is added
yet — those are owned by Tasks 2+.

The layout mirrors the patterns already in the workspace:

- `src/robot_touch_panel/` — standalone `Tkinter` operator GUI with a
  `console_scripts` entry point and a `python …/main.py` runner.
- `src/museum_pointing_selector/` — `ament_python` package that bundles
  `config/`, `launch/`, and `test/` and exposes a typed loader/validator for
  `semantic_map.yaml`.
- `scripts/museum_pointing_annotate.py` — the **existing CLI annotation
  tool** that this GUI must complement, **not replace**.

---

## 1. Package Identity

| Field            | Value                                                                 |
|------------------|-----------------------------------------------------------------------|
| ROS package name | `museum_pointing_selector_gui`                                        |
| Python module    | `museum_pointing_selector_gui`                                        |
| Directory        | `/root/robot_ws/src/museum_pointing_selector_gui/`                    |
| Description      | Standalone `Tkinter` operator GUI for editing the museum pointing semantic map. |
| Build type       | `ament_python` (matches the local `ament_python` convention).         |
| Status           | Layout-only (Task 1). Code lands in Tasks 2–13.                       |

The directory is intentionally a sibling of `museum_pointing_selector/`, not
a subpackage of it. The GUI consumes the semantic-map validator and loader
as **imports across an independent package boundary**, never as a fork of the
runtime node.

---

## 2. Standalone Entry Point

The GUI is launched as a regular `ros2 run` console script, completely
independent of `scripts/start_museum_demo.sh` and the live museum runtime.

```text
ros2 run museum_pointing_selector_gui museum_pointing_selector_gui
# equivalent direct form (also supported by the package layout):
python3 -m museum_pointing_selector_gui
```

The `console_scripts` entry point, declared by Task 2's `setup.py`, follows
the local `robot_touch_panel` pattern:

```python
entry_points={
    'console_scripts': [
        'museum_pointing_selector_gui = '
        'museum_pointing_selector_gui.main:main',
    ],
}
```

`main(argv=None) -> int` parses CLI flags (`--semantic-map`, `--schema`,
`--map-yaml`, `--map-pgm`, `--fullscreen`) and constructs a single
`AnnotationApp` instance. The `__main__.py` shim lets the module be
launched under `python3 -m museum_pointing_selector_gui` for tests and
headless harnesses.

### Runtime coupling rules

- The GUI package **must not** import `rclpy`, `museum_ui`, or any module
  from `museum_pointing_selector.museum_pointing_selector_node` /
  `museum_pointing_selector.fusion` / `museum_pointing_selector.stability_gate`.
- The GUI **must not** be referenced by `scripts/start_museum_demo.sh`,
  `scripts/start_museum_demo_tmux.sh`, or any launch file under
  `src/museum_pointing_selector/launch/`.
- The GUI is an **operator-only** tool; bringing it up does **not** start
  the navigation stack, the museum UI, or the pointing selector node.

---

## 3. Directory Layout

The shape below is the **target** layout after all 14 tasks land. Task 1
delivers only this `LAYOUT.md`; the directories/files are created
incrementally.

```text
src/museum_pointing_selector_gui/
├── LAYOUT.md                                  # this file (Task 1)
├── package.xml                                # ament marker (Task 2)
├── setup.py                                   # console_scripts + data_files (Task 2)
├── setup.cfg                                  # ament_python build config (Task 2)
├── resource/
│   └── museum_pointing_selector_gui           # ament index resource marker (Task 2)
├── museum_pointing_selector_gui/              # python module
│   ├── __init__.py                            # version + public re-exports (Task 2)
│   ├── __main__.py                            # `python -m` entry shim (Task 2)
│   ├── main.py                                # CLI args + AnnotationApp wiring (Task 2)
│   ├── gui_shell.py                           # Tk window, widgets, lifecycle (Tasks 2, 6, 7)
│   ├── data_adapters.py                       # map/exhibit/semantic-map adapters (Task 3)
│   ├── staged_state.py                        # in-memory edit model + dirty tracking (Task 4)
│   ├── write_bridge.py                        # Save/reload → validator + atomic write (Task 8)
│   ├── map_loader.py                          # museum_map.yaml + .pgm + transforms (Task 5)
│   ├── canvas_view.py                         # Tk Canvas rendering of map + overlays (Task 6)
│   ├── sidebar.py                             # exhibit/tool/dirty controls (Task 7)
│   ├── region_tool.py                         # left-drag region create/edit/delete (Task 9)
│   ├── pose_tool.py                           # pose place/edit/delete (Task 10)
│   └── save_dialogs.py                        # unsaved/conflict/error UX (Task 11)
└── test/                                      # pytest (Tasks 12, 13)
    ├── conftest.py                            # headless Tk + fixture map/semantic-map
    ├── test_data_adapters.py                  # Task 12
    ├── test_staged_state.py                   # Task 12
    ├── test_write_bridge.py                   # Task 12
    ├── test_map_loader.py                     # Task 12
    ├── test_gui_shell_launch.py               # Task 13 (headless harness)
    ├── test_region_tool.py                    # Task 13
    ├── test_pose_tool.py                      # Task 13
    └── test_save_dialogs.py                   # Task 13
```

`setup.py` mirrors `museum_pointing_selector` for `data_files` (config/test
glob) and `robot_touch_panel` for the `console_scripts` shape. The GUI does
**not** depend on `rclpy` and therefore does **not** declare it in
`package.xml`. `python3-tk`, `python3-yaml`, and `python3-pil` (only if
Task 5 proves it necessary) are the only candidate runtime deps; none of
them are added in Task 1.

---

## 4. Module Boundaries

The four top-level responsibilities the plan calls out map cleanly onto
four modules. Each module owns a single concern and talks to the others
through small, typed surfaces. **No module may import `tkinter` except
`gui_shell` / `canvas_view` / `sidebar` / `region_tool` / `pose_tool` /
`save_dialogs`** (the rendering and interaction layer). **No module may
touch the filesystem except `data_adapters`, `map_loader`, and
`write_bridge`.** Pure-logic state stays out of both groups.

### 4.1 `gui_shell` — Tk window, lifecycle, widget assembly

- Owns `tk.Tk()`, geometry, fullscreen flag, and `WM_DELETE_WINDOW` handling.
- Wires together `canvas_view`, `sidebar`, `region_tool`, `pose_tool`, and
  `save_dialogs`.
- Owns the dispatcher that converts operator input into staged-state
  mutations; never writes to disk.
- Reference shape: `robot_touch_panel/robot_touch_panel/main.py:TouchPanelApp`.

### 4.2 `data_adapters` — read-only adapters over repo files

- Loads `museum_map.yaml` + `museum_map.pgm` metadata
  (`src/originbot_navigation/maps/museum_map.yaml`).
- Loads the exhibit catalog from `museum_guide.ros__parameters.exhibit_ids`
  in `src/museum_guide/config/museum_guide.yaml`.
- Wraps `museum_pointing_selector.annotation_loader` /
  `museum_pointing_selector.semantic_map_validator` for typed semantic-map
  reads.
- Returns **explicit errors** for missing files, malformed YAML, or IDs
  outside the catalog. The selection surface rejects unknown exhibit IDs
  before they reach `staged_state`.
- Never writes. Never mutates the source-of-truth files.
- Implements: `load_map_metadata`, `load_map_image`, `load_exhibit_ids`,
  `load_semantic_map`, `assert_known_exhibit_id`.

### 4.3 `staged_state` — in-memory edit model + dirty tracking

- Holds: `loaded_doc`, `staged_exhibits`, `selected_exhibit_id`,
  `selected_annotation_key`, `dirty`, `on_disk_signature`, `tool_mode`.
- Mutations are create/update/delete of staged `pose` / `region` entries;
  the module never imports the filesystem.
- Tracks an **on-disk signature** (e.g. `mtime` + size or content hash) so
  the Save dialog can detect a conflict since load.
- Stores world coordinates only; pixel coordinates are never persisted
  here (they are a `canvas_view` concern).
- API surface: `load(initial_doc, signature)`, `create_pose`,
  `update_pose`, `delete_pose`, `create_region`, `update_region`,
  `delete_region`, `select_exhibit`, `select_annotation`, `dirty`,
  `signature`, `as_doc()`, `has_conflict(current_signature)`.

### 4.4 `write_bridge` — Save / reload to validator + atomic write

- Calls into
  `museum_pointing_selector.semantic_map_validator.validate_semantic_map_file`
  (Task 8) and the same temp-file-then-`os.replace` atomic write pattern
  that `scripts/museum_pointing_annotate.py:333` uses.
- Returns `(ok, error_message)` so the GUI can surface validator errors
  without partially writing the file.
- On validation failure the staged state is left intact (the operator
  keeps their edits and can fix and retry).
- API surface: `validate_staged(doc, schema_path) -> None | raises`,
  `atomic_write(path, doc) -> None`, `reload_from_disk(path) -> (doc,
  signature)`, `save(staged_doc, *, target, schema) -> SaveResult`.

### 4.5 Boundary rules (enforced by review)

- `gui_shell` is the only module allowed to construct `tk.Tk` / `ttk`
  widgets. The other GUI-layer modules (`canvas_view`, `sidebar`, etc.)
  receive a parent widget and do not own the root window.
- `data_adapters` and `write_bridge` are the only modules that may open
  the configuration files or the map image. Pure logic (`staged_state`)
  is filesystem-free and pytest-importable without any `tkinter` display.
- `write_bridge` reuses the **existing** validator and atomic-write
  contract; it does not introduce a second persistence implementation
  (plan guardrail: "no schema changes beyond current pose/region model",
  "no alternate storage format").
- `museum_pointing_selector` is treated as an **upstream dependency** of
  the GUI for the validator/loader, not a subpackage. The GUI never
  imports the runtime node (`museum_pointing_selector_node.py`,
  `fusion.py`, `stability_gate.py`, `geometry.py`, `tf_validation.py`).

---

## 5. CLI Preservation (explicit)

The pre-existing CLI annotation tool at
`/root/robot_ws/scripts/museum_pointing_annotate.py` is **preserved
verbatim** and remains the supported text-only annotation path. The GUI
is an **additive** workflow on top of the same `semantic_map.yaml`
storage and validator.

Concretely:

- `scripts/museum_pointing_annotate.py` is not modified, deleted, or
  renamed by any task in this plan.
- `scripts/start_museum_demo.sh` and `scripts/start_museum_demo_tmux.sh`
  continue to launch the live museum runtime without referencing the
  GUI package. Neither script gains a new section that calls
  `ros2 run museum_pointing_selector_gui …`.
- The GUI's own package metadata does not declare a `museum_demo` or
  `museum_runtime` exec/run dependency.
- The `docs/runbooks/run_museum_pointing_selector.md` runbook (updated
  in Task 14) explicitly documents the CLI as the text-only path and
  the GUI as the visual path, with shared storage and validator.

Both paths write to the same
`/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml`
through the same validator and the same atomic-write contract. Operators
can switch between CLI and GUI without migration; the last writer wins
on a per-file basis, and the on-disk-conflict detection in
`staged_state` warns the operator if the file changed under them.

---

## 6. Verification (Task 1 acceptance)

Task 1 is a documentation/scaffolding task. The acceptance commands are:

```bash
# Layout file exists.
test -f /root/robot_ws/src/museum_pointing_selector_gui/LAYOUT.md

# Pre-existing files that must NOT have been touched.
test -f /root/robot_ws/scripts/museum_pointing_annotate.py
test -f /root/robot_ws/scripts/start_museum_demo.sh

# GUI package directory is empty of code (no Python files yet).
! find /root/robot_ws/src/museum_pointing_selector_gui -name '*.py' -print | grep -q .

# The new package does not declare rclpy yet and has no setup.py.
! test -f /root/robot_ws/src/museum_pointing_selector_gui/setup.py
```

Evidence is written to:

- `/root/robot_ws/.omo/evidence/task-1-boundary/LAYOUT.md` (copy of this file).
- `/root/robot_ws/.omo/evidence/task-1-boundary/boundary-check.txt` with
  the captured output of the verification commands above.
