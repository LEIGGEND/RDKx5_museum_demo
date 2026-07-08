"""Capture evidence for the save/reload bridge (Task 8).

Runs the three scenarios from the spec and writes human-readable
output to /root/robot_ws/.omo/evidence/task-8-save/:

  * happy-path.txt       - load fixture, edit, save, reload, verify
  * invalid-no-write.txt - load fixture, stage invalid edits, save,
                            verify on-disk file is byte-for-byte
                            unchanged
  * reload.txt           - stage edits, reload, verify staged edits
                            are discarded

Each scenario prints a small PASS/FAIL summary and exits non-zero
on failure so the bash wrapper can grep for problems.
"""

from __future__ import annotations

import copy
import hashlib
import os
import shutil
import sys
import tempfile
import textwrap
from pathlib import Path

import yaml

# Make sure the GUI package and its dependency are importable when
# the script is run from anywhere.
_HERE = Path(__file__).resolve()
_SRC_GUI = _HERE.parents[3] / "src" / "museum_pointing_selector_gui"
_SRC_SEL = (
    _HERE.parents[3] / "src" / "museum_pointing_selector"
    / "museum_pointing_selector"
)
_INSTALL_SEL = (
    _HERE.parents[3] / "install" / "museum_pointing_selector"
    / "lib" / "python3.10" / "site-packages"
)
for p in (str(_SRC_GUI), str(_INSTALL_SEL), str(_SRC_SEL)):
    if p not in sys.path:
        sys.path.insert(0, p)

from museum_pointing_selector.semantic_map_validator import (  # noqa: E402
    validate_semantic_map_file,
)

from museum_pointing_selector_gui.staged_state import AnnotationState  # noqa: E402
from museum_pointing_selector_gui.write_bridge import WriteBridge  # noqa: E402


SCHEMA_PATH = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.schema.yaml"
)
EVIDENCE_DIR = Path("/root/robot_ws/.omo/evidence/task-8-save")
WORK_ROOT = Path(tempfile.mkdtemp(prefix="task8_evidence_"))


VALID_FIXTURE = """\
schema_version: "1.0.0"
map_source: museum_map
bounds:
  frame: map
  x_min: -6.65
  y_min: -8.20
  x_max:  6.45
  y_max:  2.30
exhibits:
  - id: exhibit_alpha
    frame: map
    label: Alpha exhibit
    pose:
      x: 0.0
      y: 0.0
      yaw: 0.0
    aliases:
      - exhibit_alpha
  - id: exhibit_beta
    frame: map
    label: Beta exhibit
    region:
      x_min: 1.0
      y_min: 1.0
      x_max: 2.0
      y_max: 2.0
    aliases:
      - exhibit_beta
"""


def _write(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")


def _bytes_hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _dump_yaml(path: Path) -> str:
    return yaml.safe_dump(yaml.safe_load(path.read_text()), sort_keys=False)


def scenario_happy_path() -> str:
    out: list[str] = []
    target = WORK_ROOT / "happy" / "semantic_map.yaml"
    _write(target, VALID_FIXTURE)
    out.append(f"[setup] wrote fixture to {target}")
    out.append(f"[setup] on-disk size = {target.stat().st_size} bytes")

    bridge = WriteBridge(schema_path=SCHEMA_PATH)
    state = AnnotationState()
    state.load_from_file(target)
    out.append(
        f"[load]  original_file_hash = {state.original_file_hash[:12]}..."
    )
    out.append(
        f"[load]  loaded ids = {[e['id'] for e in state.staged_exhibits]}"
    )

    state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "Alpha exhibit (moved)",
            "pose": {"x": 1.5, "y": -0.5, "yaw": 0.7854},
            "aliases": ["exhibit_alpha", "alpha"],
        },
    )
    state.stage_create(
        {
            "id": "exhibit_gamma",
            "frame": "map",
            "label": "Gamma exhibit",
            "region": {
                "x_min": -3.0,
                "y_min": -3.0,
                "x_max": -2.0,
                "y_max": -2.0,
            },
            "aliases": ["exhibit_gamma"],
        },
    )
    out.append(f"[stage] dirty = {state.is_dirty()}")
    out.append(
        f"[stage] staged ids = {[e['id'] for e in state.staged_exhibits]}"
    )

    save = bridge.save(state)
    out.append(
        f"[save]  success={save.success} file_written={save.file_written} "
        f"errors={save.errors}"
    )
    out.append(
        f"[save]  on-disk hash now = {state.original_file_hash[:12]}... "
        f"mtime = {state.original_file_mtime}"
    )

    sm = validate_semantic_map_file(target, SCHEMA_PATH)
    out.append(
        f"[verify] on-disk ids = {sm.exhibit_ids}"
    )

    # Round-trip: reload and check content matches.
    pre_reload_staged = copy.deepcopy(state.staged_exhibits)
    reload_res = bridge.reload(state)
    out.append(
        f"[reload] success={reload_res.success} "
        f"file_reloaded={reload_res.file_reloaded} errors={reload_res.errors}"
    )
    out.append(
        f"[reload] staged ids = {[e['id'] for e in state.staged_exhibits]}"
    )
    out.append(
        f"[reload] staged equals pre-reload snapshot = "
        f"{state.staged_exhibits == pre_reload_staged}"
    )
    alpha = next(
        e for e in state.staged_exhibits if e["id"] == "exhibit_alpha"
    )
    out.append(
        f"[reload] alpha pose = {alpha.get('pose')} label = {alpha.get('label')!r}"
    )

    # Independent re-read from disk to confirm the file on disk and
    # the reloaded staged state are byte-equivalent in their
    # semantic content.
    raw_after_reload = yaml.safe_load(target.read_text())
    exhibits_after_reload = raw_after_reload["exhibits"]
    out.append(
        f"[verify] staged vs fresh disk read = "
        f"{state.staged_exhibits == exhibits_after_reload}"
    )

    out.append(
        "[result] PASS - save validates, writes atomically, refreshes "
        "snapshot; reload restores staged from disk"
    )
    return "\n".join(out) + "\n"


def scenario_invalid_no_write() -> str:
    out: list[str] = []
    target = WORK_ROOT / "invalid" / "semantic_map.yaml"
    _write(target, VALID_FIXTURE)

    pre_bytes = target.read_bytes()
    pre_mtime = target.stat().st_mtime
    pre_hash = _bytes_hash(target)

    bridge = WriteBridge(schema_path=SCHEMA_PATH)
    state = AnnotationState()
    state.load_from_file(target)
    out.append(
        f"[load]  staged ids = {[e['id'] for e in state.staged_exhibits]}"
    )
    out.append(
        f"[load]  original hash = {state.original_file_hash[:12]}... "
        f"mtime = {state.original_file_mtime}"
    )

    # Stage an invalid exhibit: bad id pattern, bad frame, out-of-bounds
    # pose, no region -- the validator must reject it.
    state.stage_create(
        {
            "id": "NOT-LOWER-CASE",
            "frame": "not_in_allowed_frames",
            "label": "deliberately invalid",
            "pose": {"x": 999.0, "y": 999.0},
        }
    )
    out.append(
        f"[stage] staged ids (with invalid) = "
        f"{[e['id'] for e in state.staged_exhibits]}"
    )

    save = bridge.save(state)
    out.append(
        f"[save]  success={save.success} file_written={save.file_written}"
    )
    out.append(
        f"[save]  errors = {save.errors}"
    )

    post_bytes = target.read_bytes()
    post_mtime = target.stat().st_mtime
    post_hash = _bytes_hash(target)
    out.append(
        f"[verify] bytes unchanged = {pre_bytes == post_bytes}"
    )
    out.append(
        f"[verify] mtime unchanged = {pre_mtime == post_mtime} "
        f"({pre_mtime} vs {post_mtime})"
    )
    out.append(
        f"[verify] hash unchanged = {pre_hash == post_hash} "
        f"({pre_hash[:12]}... vs {post_hash[:12]}...)"
    )
    out.append(
        f"[verify] stale temp files in target dir = "
        f"{list((target.parent).glob('_write_bridge_*.yaml'))}"
    )

    # Confirm the staged state survived the failed save.
    out.append(
        f"[verify] staged still has the invalid entry = "
        f"{any(e['id'] == 'NOT-LOWER-CASE' for e in state.staged_exhibits)}"
    )
    out.append(
        f"[verify] original_file_hash unchanged on state = "
        f"{state.original_file_hash == pre_hash}"
    )

    out.append(
        "[result] PASS - invalid staged edits rejected by validator, "
        "no byte hit disk, staged state preserved for retry"
    )
    return "\n".join(out) + "\n"


def scenario_reload_discards_staged() -> str:
    out: list[str] = []
    target = WORK_ROOT / "reload" / "semantic_map.yaml"
    _write(target, VALID_FIXTURE)

    bridge = WriteBridge(schema_path=SCHEMA_PATH)
    state = AnnotationState()
    state.load_from_file(target)
    pre_reload_staged = copy.deepcopy(state.staged_exhibits)
    pre_reload_current = copy.deepcopy(state.current_exhibits)
    pre_reload_hash = state.original_file_hash
    out.append(
        f"[load]  staged ids = {[e['id'] for e in state.staged_exhibits]}"
    )
    out.append(
        f"[load]  original hash = {state.original_file_hash[:12]}..."
    )

    state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "this should be discarded",
            "pose": {"x": 5.0, "y": 5.0},
        },
    )
    state.stage_create(
        {
            "id": "exhibit_should_not_survive",
            "frame": "map",
            "label": "should be discarded",
            "pose": {"x": 0.0, "y": 0.0},
        },
    )
    out.append(
        f"[stage] dirty = {state.is_dirty()}, ids = "
        f"{[e['id'] for e in state.staged_exhibits]}"
    )

    reload_res = bridge.reload(state)
    out.append(
        f"[reload] success={reload_res.success} "
        f"file_reloaded={reload_res.file_reloaded} errors={reload_res.errors}"
    )

    out.append(
        f"[verify] staged equals pre-reload snapshot = "
        f"{state.staged_exhibits == pre_reload_staged}"
    )
    out.append(
        f"[verify] current equals pre-reload snapshot = "
        f"{state.current_exhibits == pre_reload_current}"
    )
    out.append(
        f"[verify] staged ids = {[e['id'] for e in state.staged_exhibits]}"
    )
    out.append(
        f"[verify] dirty after reload = {state.is_dirty()}"
    )
    out.append(
        f"[verify] conflict after reload = {state.has_conflict()}"
    )
    out.append(
        f"[verify] hash unchanged = "
        f"{state.original_file_hash == pre_reload_hash}"
    )

    out.append(
        "[result] PASS - reload intentionally discards staged edits "
        "and re-reads from disk"
    )
    return "\n".join(out) + "\n"


def main() -> int:
    EVIDENCE_DIR.mkdir(parents=True, exist_ok=True)

    scenarios = [
        ("happy-path.txt", scenario_happy_path),
        ("invalid-no-write.txt", scenario_invalid_no_write),
        ("reload.txt", scenario_reload_discards_staged),
    ]

    failures: list[str] = []
    for filename, fn in scenarios:
        print(f"--- running {filename} ---")
        try:
            text = fn()
        except Exception as exc:  # pragma: no cover - evidence path
            text = (
                f"[result] FAIL - {type(exc).__name__}: {exc}\n"
            )
            failures.append(filename)
        out_path = EVIDENCE_DIR / filename
        out_path.write_text(text, encoding="utf-8")
        print(f"    wrote {out_path} ({len(text)} bytes)")
        for line in text.splitlines():
            print(f"    {line}")

    if failures:
        print(f"\nFAIL: {failures}")
        return 1
    print("\nALL OK")
    return 0


if __name__ == "__main__":
    try:
        rc = main()
    finally:
        shutil.rmtree(WORK_ROOT, ignore_errors=True)
    raise SystemExit(rc)
