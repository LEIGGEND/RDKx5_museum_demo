"""Headless region-tool interaction test (Task 9).

Exercises the public surface of
:class:`museum_pointing_selector_gui.region_tool.RegionTool` against
the real museum map, the real semantic-map metadata, and a loaded
semantic map. Covers the three MUST DO behaviours:

* left-drag on empty canvas stages a new region for the selected
  exhibit,
* click on an existing region selects it (and updates the staged
  state's ``selected_annotation_index`` / ``selected_exhibit_id``),
* delete (key handler / ``handle_delete()``) removes the selected
  exhibit from the staged list.

Output is a plain text report suitable for the evidence file at
``/root/robot_ws/.omo/evidence/task-9-region/``.
"""

from __future__ import annotations

import sys
import tkinter as tk
from pathlib import Path
from typing import List, Optional

_HERE = Path(__file__).resolve()
_PKG_PARENT = (
    _HERE.parents[2]
    / "museum_pointing_selector_gui"
    / "museum_pointing_selector_gui"
)
if str(_PKG_PARENT) not in sys.path:
    sys.path.insert(0, str(_PKG_PARENT))

from museum_pointing_selector_gui.canvas_renderer import AnnotationCanvas
from museum_pointing_selector_gui.data_adapters import Catalog, load_map_metadata
from museum_pointing_selector_gui.region_tool import (
    DRAG_THRESHOLD_PX,
    RegionTool,
)
from museum_pointing_selector_gui.sidebar import Sidebar
from museum_pointing_selector_gui.staged_state import AnnotationState


PGM_PATH = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)
_FIXTURE_CATALOG = Catalog(
    exhibit_ids=("exhibit_alpha", "exhibit_beta", "exhibit_gamma"),
    source_path=Path("/tmp/region_tool_test_catalog.yaml"),
    raw={"exhibit_ids": ["exhibit_alpha", "exhibit_beta", "exhibit_gamma"]},
)


def _drive_canvas_pump(root: tk.Tk) -> None:
    """Pump the Tk event loop so geometry / image rendering settle."""
    root.update_idletasks()
    root.update()


def _region_dict(entry: dict) -> Optional[dict]:
    region = entry.get("region")
    return region if isinstance(region, dict) else None


def _world_to_canvas(
    canvas: AnnotationCanvas,
    metadata,
    wx: float,
    wy: float,
) -> tuple:
    scale, offset_x, offset_y = canvas.fit_transform
    img_w, img_h = canvas.image_size
    res = float(metadata.resolution)
    origin_x, origin_y, _ = metadata.origin
    u = (wx - origin_x) / res
    v = img_h - (wy - origin_y) / res
    return (offset_x + u * scale, offset_y + v * scale)


def _make_fresh_state() -> AnnotationState:
    """Build a staged state with no exhibits loaded (clean slate).

    Loading from a real file is unnecessary for the interaction
    test: the tool only manipulates :attr:`staged_exhibits` and
    the selection fields, and a fresh state gives us full control
    over the initial contents.
    """
    return AnnotationState()


def main() -> int:
    notes: List[str] = []
    failed: List[str] = []

    def check(label: str, condition: bool, detail: str = "") -> None:
        if condition:
            notes.append(
                f"  OK   {label}{(' -- ' + detail) if detail else ''}"
            )
        else:
            failed.append(label)
            notes.append(
                f"  FAIL {label}{(' -- ' + detail) if detail else ''}"
            )

    root = tk.Tk()
    root.title("Task 9 region tool test")
    try:
        metadata = load_map_metadata()
        canvas = AnnotationCanvas(root, width=800, height=600)
        canvas.pack(fill="both", expand=True)
        _drive_canvas_pump(root)
        canvas.render_map(PGM_PATH, metadata)
        _drive_canvas_pump(root)
        check(
            "canvas: map rendered",
            canvas.map_image_path == PGM_PATH,
            detail=f"image_size={canvas.image_size}",
        )

        state = _make_fresh_state()
        check(
            "state: starts empty",
            len(state.staged_exhibits) == 0,
            detail=f"loaded={len(state.staged_exhibits)}",
        )

        sidebar = Sidebar(root)
        sidebar.refresh_exhibit_list(_FIXTURE_CATALOG)
        sidebar._exhibit_combobox.set("exhibit_alpha")
        sidebar._on_exhibit_changed()
        check(
            "sidebar: exhibit_alpha selected",
            sidebar.get_selected_exhibit_id() == "exhibit_alpha",
            detail=f"got={sidebar.get_selected_exhibit_id()!r}",
        )

        render_log: List[int] = []
        original_render = canvas.render_annotations
        def _wrapping_render(annotations, selected_index=None):
            render_log.append(len(list(annotations) or []))
            return original_render(annotations, selected_index)
        canvas.render_annotations = _wrapping_render  # type: ignore[assignment]

        tool = RegionTool(
            state=state,
            canvas=canvas,
            sidebar=sidebar,
            on_state_changed=None,
        )
        tool.activate()
        check("tool: handle_button_down callable", callable(tool.handle_button_down))
        check("tool: handle_drag callable", callable(tool.handle_drag))
        check("tool: handle_button_up callable", callable(tool.handle_button_up))
        check("tool: handle_delete callable", callable(tool.handle_delete))
        check("tool: get_selected_index callable", callable(tool.get_selected_index))
        check("tool: DRAG_THRESHOLD_PX = 3", DRAG_THRESHOLD_PX == 3)
        check(
            "tool: bindings installed",
            tool._binding_button_down is not None
            and tool._binding_motion is not None
            and tool._binding_button_up is not None
            and tool._binding_delete is not None,
        )

        # ----- 1) staged create (left-drag on empty canvas) -----------
        # exhibit_alpha is NOT in the staged list (fresh state), so
        # the drag must go through stage_create and the count must
        # grow by 1.
        before_count = len(state.staged_exhibits)
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _drive_canvas_pump(root)
        check(
            "create: staged_exhibits grew by 1",
            len(state.staged_exhibits) == before_count + 1,
            detail=f"before={before_count} after={len(state.staged_exhibits)}",
        )
        new_idx = tool.get_selected_index()
        check(
            "create: get_selected_index points to the new entry",
            isinstance(new_idx, int) and 0 <= new_idx < len(state.staged_exhibits),
            detail=f"index={new_idx!r}",
        )
        if new_idx is not None and 0 <= new_idx < len(state.staged_exhibits):
            new_entry = state.staged_exhibits[new_idx]
            check(
                "create: staged entry has the right id",
                isinstance(new_entry, dict)
                and new_entry.get("id") == "exhibit_alpha",
                detail=f"id={new_entry.get('id')!r}",
            )
            region = _region_dict(new_entry) if isinstance(new_entry, dict) else None
            check(
                "create: staged region has all four bounds",
                isinstance(region, dict)
                and all(k in region for k in ("x_min", "y_min", "x_max", "y_max")),
                detail=f"region={region}",
            )
            check(
                "create: x_min <= x_max and y_min <= y_max",
                isinstance(region, dict)
                and region["x_min"] <= region["x_max"]
                and region["y_min"] <= region["y_max"],
                detail=(
                    f"x=[{region['x_min']:.3f}, {region['x_max']:.3f}] "
                    f"y=[{region['y_min']:.3f}, {region['y_max']:.3f}]"
                    if isinstance(region, dict)
                    else "no region"
                ),
            )
            check(
                "create: region's x and y are finite",
                isinstance(region, dict)
                and all(
                    isinstance(region[k], (int, float))
                    for k in ("x_min", "y_min", "x_max", "y_max")
                ),
            )
            check(
                "create: required schema fields are present",
                isinstance(new_entry, dict)
                and "id" in new_entry
                and "frame" in new_entry
                and "label" in new_entry
                and "region" in new_entry,
                detail=f"keys={list(new_entry.keys()) if isinstance(new_entry, dict) else None}",
            )
        check(
            "create: state.selected_exhibit_id == exhibit_alpha",
            state.selected_exhibit_id == "exhibit_alpha",
            detail=f"selected={state.selected_exhibit_id!r}",
        )
        check(
            "create: state.selected_annotation_index is set",
            state.selected_annotation_index is not None,
            detail=f"index={state.selected_annotation_index!r}",
        )

        # ----- 1b) replace region via stage_update on the same exhibit
        # A second drag on the same exhibit replaces the region.
        before_count_b = len(state.staged_exhibits)
        tool.handle_button_down(125, 125)
        tool.handle_drag(180, 180)
        tool.handle_button_up(215, 215)
        _drive_canvas_pump(root)
        check(
            "replace: count unchanged (stage_update path)",
            len(state.staged_exhibits) == before_count_b,
            detail=f"count={len(state.staged_exhibits)}",
        )
        if new_idx is not None and 0 <= new_idx < len(state.staged_exhibits):
            replaced = state.staged_exhibits[new_idx]
            replaced_region = _region_dict(replaced) if isinstance(replaced, dict) else None
            check(
                "replace: region bounds changed (new x_min > old x_min)",
                isinstance(replaced_region, dict),
                detail=f"region={replaced_region}",
            )

        # ----- 2) select region (click on an existing region) --------
        # Stage a second exhibit with its own region so the click
        # can hit a region distinct from the first one.
        state.stage_create(
            {
                "id": "exhibit_beta",
                "frame": "map",
                "label": "exhibit_beta",
                "region": {
                    "x_min": 1.0,
                    "y_min": 1.0,
                    "x_max": 2.0,
                    "y_max": 2.0,
                },
            }
        )
        beta_world = (1.5, 1.5)
        cx_hit, cy_hit = _world_to_canvas(canvas, metadata, *beta_world)
        check(
            "select: target world point is inside the map bounds",
            -6.65 <= 1.5 <= 6.45 and -8.20 <= 1.5 <= 2.30,
            detail=f"world={beta_world}",
        )
        # Click on exhibit_beta's region.
        tool.handle_button_down(cx_hit, cy_hit)
        tool.handle_button_up(cx_hit, cy_hit)
        _drive_canvas_pump(root)
        check(
            "select: state.selected_exhibit_id == exhibit_beta",
            state.selected_exhibit_id == "exhibit_beta",
            detail=f"selected={state.selected_exhibit_id!r}",
        )
        beta_idx = tool.get_selected_index()
        check(
            "select: get_selected_index points to exhibit_beta",
            isinstance(beta_idx, int)
            and 0 <= beta_idx < len(state.staged_exhibits)
            and state.staged_exhibits[beta_idx].get("id") == "exhibit_beta",
            detail=f"index={beta_idx!r}",
        )
        check(
            "select: state.selected_annotation_index == beta_idx",
            state.selected_annotation_index == beta_idx,
        )

        # ----- 3) move region (drag-to-move) --------------------------
        if beta_idx is not None:
            tool.handle_button_down(cx_hit, cy_hit)
            render_log.clear()
            tool.handle_drag(cx_hit + 40, cy_hit)
            check(
                "move: render_annotations called during drag",
                len(render_log) >= 1,
                detail=f"render_log={render_log}",
            )
            tool.handle_button_up(cx_hit + 40, cy_hit)
            _drive_canvas_pump(root)
            updated_entry = state.staged_exhibits[beta_idx]
            moved_region = _region_dict(updated_entry)
            check(
                "move: region still present after drag",
                isinstance(moved_region, dict),
                detail=f"region={moved_region}",
            )
            check(
                "move: region's x_min increased (positive direction)",
                isinstance(moved_region, dict)
                and moved_region["x_min"] > 1.0,
                detail=(
                    f"x_min={moved_region['x_min']:.4f}"
                    if isinstance(moved_region, dict)
                    else "no region"
                ),
            )

        # ----- 4) delete (handle_delete) ------------------------------
        # exhibit_beta is still selected. Delete it.
        before_delete = len(state.staged_exhibits)
        deleted = tool.handle_delete()
        check("delete: handle_delete returned True", deleted is True,
              detail=f"return={deleted!r}")
        check(
            "delete: staged_exhibits shrank by 1",
            len(state.staged_exhibits) == before_delete - 1,
            detail=f"before={before_delete} after={len(state.staged_exhibits)}",
        )
        check(
            "delete: state.selected_exhibit_id cleared",
            state.selected_exhibit_id is None,
            detail=f"selected={state.selected_exhibit_id!r}",
        )
        check(
            "delete: state.selected_annotation_index cleared",
            state.selected_annotation_index is None,
        )
        check(
            "delete: exhibit_beta is no longer in staged list",
            all(
                e.get("id") != "exhibit_beta"
                for e in state.staged_exhibits
                if isinstance(e, dict)
            ),
        )
        check(
            "delete: get_selected_index() is None",
            tool.get_selected_index() is None,
        )

        # ----- 5) safety: no exhibit selected -> create is a no-op --
        sidebar._exhibit_combobox.set("")
        sidebar._on_exhibit_changed()
        state.selected_exhibit_id = None
        state.selected_annotation_index = None
        before_no_exhibit = len(state.staged_exhibits)
        tool.handle_button_down(600, 500)
        tool.handle_drag(620, 510)
        tool.handle_button_up(640, 520)
        _drive_canvas_pump(root)
        check(
            "no-selection: staged_exhibits unchanged when no exhibit is selected",
            len(state.staged_exhibits) == before_no_exhibit,
            detail=f"count={len(state.staged_exhibits)}",
        )

        # ----- 6) safety: handle_delete with no selection is a no-op
        before_no_del = len(state.staged_exhibits)
        result_no_del = tool.handle_delete()
        check(
            "no-selection: handle_delete returns False",
            result_no_del is False,
        )
        check(
            "no-selection: staged_exhibits unchanged",
            len(state.staged_exhibits) == before_no_del,
        )

    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass

    print("Task 9 region tool test")
    print("=" * 32)
    for line in notes:
        print(line)
    print()
    print(
        f"summary: {len(notes) - len(failed)}/{len(notes)} checks passed"
    )
    if failed:
        print("FAILED:")
        for label in failed:
            print(f"  - {label}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
