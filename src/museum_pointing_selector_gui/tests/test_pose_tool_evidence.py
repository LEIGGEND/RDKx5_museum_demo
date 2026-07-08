"""Evidence harness for PoseTool (Task 10).

Headless Tk smoke test that exercises every public method of
:class:`museum_pointing_selector_gui.pose_tool.PoseTool` against the
real museum map and a temporary copy of the operator-authored
``semantic_map.yaml``. Runs under ``xvfb-run`` and writes a single
mode's evidence to stdout so the caller can redirect into the
right evidence file.

Modes (selected by ``--mode``):

* ``place-pose`` -- pose placement: pick an exhibit ID, click the
  canvas at a known pixel, verify a new staged pose at the
  expected world coordinates, and verify the on-disk file is
  byte-identical to the input.
* ``edit-yaw`` -- yaw editing: stage a pose, then write a yaw
  value into the editor entry and click Apply. Verify the staged
  pose's ``x``/``y`` are preserved and the new yaw appears.
* ``delete-pose`` -- pose deletion: stage a pose, then call
  :meth:`PoseTool.handle_delete`. Verify the exhibit is removed
  from the staged list and the file on disk is unchanged.

Usage::

    xvfb-run python3 .../task_10_pose_evidence.py --mode place-pose
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import shutil
import sys
import tempfile
import tkinter as tk
from pathlib import Path
from typing import List, Tuple

_HERE = Path(__file__).resolve()
for candidate in (
    Path("/root/robot_ws/install/museum_pointing_selector_gui/lib/python3.10/site-packages"),
    Path("/root/robot_ws/install/museum_pointing_selector/lib/python3.10/site-packages"),
    Path("/root/robot_ws/src/museum_pointing_selector_gui"),
    Path("/root/robot_ws/src/museum_pointing_selector"),
):
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from museum_pointing_selector_gui.canvas_renderer import AnnotationCanvas
from museum_pointing_selector_gui.data_adapters import (
    load_catalog,
    load_map_metadata,
)
from museum_pointing_selector_gui.pose_tool import PoseTool
from museum_pointing_selector_gui.sidebar import Sidebar
from museum_pointing_selector_gui.staged_state import AnnotationState


SEMANTIC_MAP_SRC = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml"
)
PGM_PATH = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _make_tmp_semantic_map() -> Path:
    tmp = Path(tempfile.mkdtemp(prefix="pose_tool_evidence_"))
    dst = tmp / "semantic_map.yaml"
    shutil.copy2(SEMANTIC_MAP_SRC, dst)
    return dst


def _build_gui(
    tmp_semantic_map: Path,
) -> Tuple[tk.Tk, AnnotationCanvas, Sidebar, AnnotationState, PoseTool]:
    root = tk.Tk()
    root.title("PoseTool evidence")
    root.geometry("900x700")

    state = AnnotationState()
    state.load_from_file(tmp_semantic_map)

    canvas = AnnotationCanvas(root, width=800, height=600)
    canvas.pack(side="left", fill="both", expand=True)
    root.update_idletasks()
    root.update()
    metadata = load_map_metadata()
    canvas.render_map(PGM_PATH, metadata)
    root.update_idletasks()
    root.update()

    catalog = load_catalog()
    sidebar = Sidebar(root, catalog=catalog)
    sidebar.pack(side="right", fill="y")
    root.update_idletasks()
    root.update()

    pose_tool = PoseTool(state=state, canvas=canvas, sidebar=sidebar)
    pose_tool.get_pose_editor_widget()
    root.update_idletasks()
    root.update()

    return root, canvas, sidebar, state, pose_tool


def _print_header(mode: str) -> None:
    print(f"Task 10 PoseTool evidence -- mode={mode}")
    print("=" * 60)


def _print_check(label: str, ok: bool, detail: str = "") -> bool:
    tag = "OK  " if ok else "FAIL"
    line = f"  {tag} {label}"
    if detail:
        line += f" -- {detail}"
    print(line)
    return ok


def _select_exhibit(sidebar: Sidebar, exhibit_id: str) -> None:
    sidebar._exhibit_combobox.set(exhibit_id)
    sidebar._on_exhibit_changed(None)


def _find_entry(state: AnnotationState, exhibit_id: str):
    for entry in state.staged_exhibits:
        if entry.get("id") == exhibit_id:
            return entry
    return None


def _expected_world(
    canvas: AnnotationCanvas, cx: float, cy: float
) -> Tuple[float, float]:
    """Reproduce the canvas->world transform inline for cross-checking."""
    scale, off_x, off_y = canvas.fit_transform
    img_w, img_h = canvas.image_size
    origin = canvas.map_metadata.origin
    res = canvas.map_metadata.resolution
    u = (cx - off_x) / scale
    v = (cy - off_y) / scale
    world_x = u * res + float(origin[0])
    world_y = (img_h - v) * res + float(origin[1])
    return world_x, world_y


def _exhibit_count(state: AnnotationState, exhibit_id: str) -> int:
    return sum(
        1 for entry in state.staged_exhibits if entry.get("id") == exhibit_id
    )


def _round_trip(world_x: float, world_y: float) -> Tuple[float, float]:
    return world_x, world_y


def run_place_pose() -> int:
    _print_header("place-pose")
    tmp = _make_tmp_semantic_map()
    original_hash = _sha256(tmp)
    failed: List[str] = []

    root, canvas, sidebar, state, pose_tool = _build_gui(tmp)
    try:
        exhibit_id = "exhibit_001"
        _select_exhibit(sidebar, exhibit_id)
        print(f"  selected exhibit          : {exhibit_id}")
        print(f"  sidebar reports           : {sidebar.get_selected_exhibit_id()!r}")

        before_entry = copy.deepcopy(_find_entry(state, exhibit_id))
        before_pose = before_entry.get("pose") if before_entry else None
        print(f"  pre-click staged pose     : {before_pose}")

        click_x, click_y = 400.0, 300.0
        exp_x, exp_y = _expected_world(canvas, click_x, click_y)
        print(f"  clicking canvas pixel     : ({click_x}, {click_y})")
        print(f"  expected world (formula)  : ({exp_x:.4f}, {exp_y:.4f})")

        first_idx = pose_tool.handle_click(click_x, click_y)
        idx = pose_tool.handle_click(click_x + 40.0, click_y)
        print(f"  first click returned      : {first_idx}")
        print(f"  second click returned     : {idx}")
        print(f"  get_selected_index()      : {pose_tool.get_selected_index()}")
        print(f"  state.is_dirty()          : {state.is_dirty()}")

        entry = _find_entry(state, exhibit_id)
        pose = entry.get("pose") if entry else None
        print(f"  post-click staged pose    : {pose}")

        after_hash = _sha256(tmp)
        print(f"  file sha256 before        : {original_hash}")
        print(f"  file sha256 after         : {after_hash}")
        print(f"  exhibit_count for id      : {_exhibit_count(state, exhibit_id)}")

        if not _print_check(
            "second click returned a valid staged index",
            isinstance(idx, int) and idx >= 0,
            detail=f"got {idx!r}",
        ):
            failed.append("second click returned None or invalid")
        if not _print_check(
            "pose was staged as a dict with x/y",
            isinstance(pose, dict)
            and "x" in pose
            and "y" in pose,
            detail=f"pose={pose!r}",
        ):
            failed.append("staged pose missing x/y")
        if isinstance(pose, dict) and "x" in pose and "y" in pose:
            dx = abs(float(pose["x"]) - exp_x)
            dy = abs(float(pose["y"]) - exp_y)
            if not _print_check(
                "staged x matches expected world transform (<= 1e-6)",
                dx <= 1e-6,
                detail=f"dx={dx:.3e}",
            ):
                failed.append(f"staged x off by {dx:.3e}")
            if not _print_check(
                "staged y matches expected world transform (<= 1e-6)",
                dy <= 1e-6,
                detail=f"dy={dy:.3e}",
            ):
                failed.append(f"staged y off by {dy:.3e}")
        if not _print_check(
            "yaw inferred from second click",
            isinstance(pose, dict) and "yaw" in pose,
            detail=f"pose keys={sorted(pose.keys()) if isinstance(pose, dict) else pose}",
        ):
            failed.append("yaw missing after second click")
        if not _print_check(
            "state.is_dirty() flipped to True after click",
            state.is_dirty(),
        ):
            failed.append("state not dirty after click")
        if not _print_check(
            "exhibit not duplicated in staged list",
            _exhibit_count(state, exhibit_id) == 1,
            detail=f"count={_exhibit_count(state, exhibit_id)}",
        ):
            failed.append("exhibit duplicated")
        if not _print_check(
            "file sha256 unchanged (no disk write)",
            original_hash == after_hash,
            detail=f"before={original_hash[:12]}... after={after_hash[:12]}...",
        ):
            failed.append("file changed on disk before save")

        print()
        print("  no-op paths")
        _select_exhibit(sidebar, "")
        try:
            sidebar._current_exhibit_id = ""
        except AttributeError:
            pass
        no_select_idx = pose_tool.handle_click(100.0, 100.0)
        if not _print_check(
            "handle_click with no selection returns None",
            no_select_idx is None,
            detail=f"got {no_select_idx!r}",
        ):
            failed.append("handle_click without selection returned non-None")
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass
        shutil.rmtree(tmp.parent, ignore_errors=True)

    print()
    if failed:
        print(f"FAILED: {len(failed)} check(s)")
        for line in failed:
            print(f"  - {line}")
        return 1
    print("PASS: all checks succeeded")
    return 0


def run_edit_yaw() -> int:
    _print_header("edit-yaw")
    tmp = _make_tmp_semantic_map()
    original_hash = _sha256(tmp)
    failed: List[str] = []

    root, canvas, sidebar, state, pose_tool = _build_gui(tmp)
    try:
        exhibit_id = "exhibit_001"
        _select_exhibit(sidebar, exhibit_id)
        print(f"  selected exhibit          : {exhibit_id}")

        click_x, click_y = 420.0, 280.0
        exp_x, exp_y = _expected_world(canvas, click_x, click_y)
        pose_tool.handle_click(click_x, click_y)
        pose_tool.handle_click(click_x + 40.0, click_y)
        entry = _find_entry(state, exhibit_id)
        pose_after_click = copy.deepcopy(entry.get("pose"))
        print(f"  pose after initial click  : {pose_after_click}")

        yaw_value = 0.7854
        pose_tool.set_yaw(yaw_value)
        widget_yaw = pose_tool.get_yaw()
        print(f"  yaw entry value           : {widget_yaw}")

        pose_tool._on_apply()
        entry = _find_entry(state, exhibit_id)
        pose_after_apply = copy.deepcopy(entry.get("pose"))
        print(f"  pose after Apply (yaw set): {pose_after_apply}")

        if not _print_check(
            "x preserved across Apply",
            abs(pose_after_apply["x"] - pose_after_click["x"]) <= 1e-9,
            detail=f"before={pose_after_click['x']} after={pose_after_apply['x']}",
        ):
            failed.append("x mutated by Apply")
        if not _print_check(
            "y preserved across Apply",
            abs(pose_after_apply["y"] - pose_after_click["y"]) <= 1e-9,
            detail=f"before={pose_after_click['y']} after={pose_after_apply['y']}",
        ):
            failed.append("y mutated by Apply")
        if not _print_check(
            "yaw present and equal to entry value",
            "yaw" in pose_after_apply
            and abs(pose_after_apply["yaw"] - yaw_value) <= 1e-9,
            detail=f"yaw={pose_after_apply.get('yaw')!r}",
        ):
            failed.append("yaw not applied correctly")

        pose_tool.set_yaw(None)
        pose_tool._on_apply()
        entry = _find_entry(state, exhibit_id)
        pose_after_clear = copy.deepcopy(entry.get("pose"))
        print(f"  pose after Apply (blank)  : {pose_after_clear}")
        if not _print_check(
            "yaw key removed when entry blanked",
            "yaw" not in pose_after_clear,
            detail=f"pose={pose_after_clear!r}",
        ):
            failed.append("yaw not removed when entry blank")
        if not _print_check(
            "x/y still preserved after blank apply",
            abs(pose_after_clear["x"] - pose_after_click["x"]) <= 1e-9
            and abs(pose_after_clear["y"] - pose_after_click["y"]) <= 1e-9,
            detail=f"x={pose_after_clear['x']} y={pose_after_clear['y']}",
        ):
            failed.append("x/y drifted on blank apply")

        click_x_2, click_y_2 = 450.0, 320.0
        pose_tool.set_yaw(1.2345)
        pose_tool.handle_click(click_x_2, click_y_2)
        idx2 = pose_tool.handle_click(click_x_2 + 35.0, click_y_2 - 10.0)
        entry = _find_entry(state, exhibit_id)
        pose_after_reclick = copy.deepcopy(entry.get("pose"))
        exp_x2, exp_y2 = _expected_world(canvas, click_x_2, click_y_2)
        print(f"  pose after re-click w/yaw : {pose_after_reclick}")
        if not _print_check(
            "re-click updates x/y",
            abs(pose_after_reclick["x"] - exp_x2) <= 1e-6
            and abs(pose_after_reclick["y"] - exp_y2) <= 1e-6,
            detail=f"exp=({exp_x2:.4f},{exp_y2:.4f}) got=({pose_after_reclick['x']:.4f},{pose_after_reclick['y']:.4f})",
        ):
            failed.append("re-click did not move pose")
        if not _print_check(
            "re-click attaches yaw from entry when non-blank",
            "yaw" in pose_after_reclick
            and abs(pose_after_reclick["yaw"] - 1.2345) <= 1e-9,
            detail=f"yaw={pose_after_reclick.get('yaw')!r}",
        ):
            failed.append("re-click did not attach yaw")

        after_hash = _sha256(tmp)
        if not _print_check(
            "file sha256 unchanged across yaw edits",
            after_hash == original_hash,
            detail=f"before={original_hash[:12]}... after={after_hash[:12]}...",
        ):
            failed.append("file changed on disk during edits")

        print()
        print("  invalid yaw paths")
        for bad in ("not-a-number", "NaN", "Infinity"):
            pose_tool._yaw_var.set(bad)
            parsed = pose_tool.get_yaw()
            ok = parsed is None
            _print_check(
                f"get_yaw({bad!r}) returns None",
                ok,
                detail=f"got {parsed!r}",
            )
            if not ok:
                failed.append(f"bad yaw {bad!r} accepted")
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass
        shutil.rmtree(tmp.parent, ignore_errors=True)

    print()
    if failed:
        print(f"FAILED: {len(failed)} check(s)")
        for line in failed:
            print(f"  - {line}")
        return 1
    print("PASS: all checks succeeded")
    return 0


def run_delete_pose() -> int:
    _print_header("delete-pose")
    tmp = _make_tmp_semantic_map()
    original_hash = _sha256(tmp)
    failed: List[str] = []

    root, canvas, sidebar, state, pose_tool = _build_gui(tmp)
    try:
        exhibit_id = "exhibit_001"
        _select_exhibit(sidebar, exhibit_id)
        print(f"  selected exhibit          : {exhibit_id}")

        before_count = _exhibit_count(state, exhibit_id)
        print(f"  pre-delete exhibit count  : {before_count}")
        print(f"  pre-delete is_dirty       : {state.is_dirty()}")

        ok = pose_tool.handle_delete()
        print(f"  handle_delete returned    : {ok}")
        print(f"  post-delete exhibit count : {_exhibit_count(state, exhibit_id)}")
        print(f"  post-delete is_dirty      : {state.is_dirty()}")

        if not _print_check(
            "handle_delete returned True",
            ok,
        ):
            failed.append("handle_delete returned False")
        if not _print_check(
            "exhibit removed from staged list",
            _exhibit_count(state, exhibit_id) == 0,
            detail=f"remaining={_exhibit_count(state, exhibit_id)}",
        ):
            failed.append("exhibit not deleted")
        if not _print_check(
            "is_dirty True after delete",
            state.is_dirty(),
        ):
            failed.append("state not dirty after delete")

        after_hash = _sha256(tmp)
        if not _print_check(
            "file sha256 unchanged (delete is staged only)",
            after_hash == original_hash,
            detail=f"before={original_hash[:12]}... after={after_hash[:12]}...",
        ):
            failed.append("file changed on disk after delete")

        print()
        print("  no-op paths")
        again = pose_tool.handle_delete()
        if not _print_check(
            "second handle_delete returns False (already gone)",
            again is False,
            detail=f"got {again!r}",
        ):
            failed.append("double-delete did not return False")

        for entry in state.staged_exhibits:
            print(f"  remaining staged id       : {entry.get('id')!r}")

        pose_tool.handle_click(380.0, 290.0)
        place_idx = pose_tool.handle_click(420.0, 290.0)
        print(f"  re-place handle_click idx : {place_idx}")
        if not _print_check(
            "re-place after delete stages a fresh entry",
            isinstance(place_idx, int)
            and _exhibit_count(state, exhibit_id) == 1,
            detail=f"count={_exhibit_count(state, exhibit_id)}",
        ):
            failed.append("could not re-place after delete")
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass
        shutil.rmtree(tmp.parent, ignore_errors=True)

    print()
    if failed:
        print(f"FAILED: {len(failed)} check(s)")
        for line in failed:
            print(f"  - {line}")
        return 1
    print("PASS: all checks succeeded")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode",
        choices=("place-pose", "edit-yaw", "delete-pose"),
        required=True,
    )
    args = parser.parse_args()

    if args.mode == "place-pose":
        return run_place_pose()
    if args.mode == "edit-yaw":
        return run_edit_yaw()
    if args.mode == "delete-pose":
        return run_delete_pose()
    raise AssertionError("unreachable")


if __name__ == "__main__":
    raise SystemExit(main())
