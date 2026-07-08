"""Visual selection-state test for AnnotationCanvas (Task 6).

Exercises the selected-vs-unselected drawing path explicitly: with the
same three annotations and a chosen ``selected_index``, we assert that

* the rectangle at that index uses the "selected" outline colour and
  outline width,
* every other rectangle uses the "unselected" outline colour and width,
* the pose oval outline is the same in both states (selection only
  affects regions in v1),
* the selected rectangle's *centre* in canvas pixels falls where we
  expect it to (sanity check on the world->canvas transform).

Saves its findings to stdout so the caller can redirect them into the
evidence file. Intended to be run under ``xvfb-run``.

Usage (from the package source root)::

    PYTHONPATH=src xvfb-run \\
        python3 src/museum_pointing_selector_gui/tests/test_canvas_selection_visuals.py
"""

from __future__ import annotations

import sys
import tkinter as tk
from pathlib import Path
from types import SimpleNamespace
from typing import Any, List

_HERE = Path(__file__).resolve()
_PKG_PARENT = _HERE.parents[2] / "museum_pointing_selector_gui" / "museum_pointing_selector_gui"
if str(_PKG_PARENT) not in sys.path:
    sys.path.insert(0, str(_PKG_PARENT))

for candidate in (
    Path("/root/robot_ws/install/museum_pointing_selector_gui/lib/python3.10/site-packages"),
    Path("/root/robot_ws/install/museum_pointing_selector/lib/python3.10/site-packages"),
    Path("/root/robot_ws/src/museum_pointing_selector_gui"),
    Path("/root/robot_ws/src/museum_pointing_selector"),
):
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from museum_pointing_selector_gui.canvas_renderer import AnnotationCanvas
from museum_pointing_selector_gui.data_adapters import load_map_metadata


PGM_PATH = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)


def _make_annotations() -> List[Any]:
    return [
        SimpleNamespace(
            id="exhibit_001",
            frame="map",
            label="A",
            pose=SimpleNamespace(x=-1.80, y=0.50, yaw=0.0),
            region=SimpleNamespace(
                x_min=-2.30, y_min=0.25, x_max=-1.30, y_max=0.75
            ),
        ),
        SimpleNamespace(
            id="exhibit_002",
            frame="map",
            label="B",
            pose=SimpleNamespace(x=3.20, y=-2.50, yaw=1.5708),
            region=SimpleNamespace(
                x_min=2.70, y_min=-3.00, x_max=3.70, y_max=-2.00
            ),
        ),
        SimpleNamespace(
            id="exhibit_003",
            frame="map",
            label="C",
            pose=SimpleNamespace(x=-4.00, y=-5.00, yaw=3.1415),
            region=SimpleNamespace(
                x_min=-4.50, y_min=-5.40, x_max=-3.50, y_max=-4.60
            ),
        ),
    ]


def _rects_by_index(canvas: AnnotationCanvas) -> List[int]:
    return [iid for iid in canvas.find_all() if canvas.type(iid) == "rectangle"]


def _ovals_by_index(canvas: AnnotationCanvas) -> List[int]:
    return [iid for iid in canvas.find_all() if canvas.type(iid) == "oval"]


def _lines_by_index(canvas: AnnotationCanvas) -> List[int]:
    return [iid for iid in canvas.find_all() if canvas.type(iid) == "line"]


def _check(label: str, ok: bool, detail: str = "", log: list = None) -> None:
    tag = "OK  " if ok else "FAIL"
    line = f"  {tag} {label}" + (f" -- {detail}" if detail else "")
    print(line)
    if log is not None:
        log.append((ok, line))


def main() -> int:
    metadata = load_map_metadata()
    annotations = _make_annotations()

    root = tk.Tk()
    root.title("Task 6 selection visuals")
    canvas = AnnotationCanvas(root, width=800, height=600)
    canvas.pack(fill="both", expand=True)
    root.update_idletasks()
    root.update()
    canvas.render_map(PGM_PATH, metadata)

    log: list = []
    failed = 0

    print("Task 6 selection visuals")
    print("=" * 32)
    print(f"selected colour : {AnnotationCanvas.REGION_OUTLINE_SELECTED}")
    print(f"unselected      : {AnnotationCanvas.REGION_OUTLINE_DEFAULT}")
    print(f"selected width  : {AnnotationCanvas.REGION_WIDTH_SELECTED}")
    print(f"unselected width: {AnnotationCanvas.REGION_WIDTH_DEFAULT}")
    print(f"pose outline    : {AnnotationCanvas.POSE_OUTLINE}")
    print(f"pose fill       : {AnnotationCanvas.POSE_FILL}")
    print()

    for selected_index in (0, 1, 2):
        print(f"-- selected_index={selected_index} --")
        canvas.render_annotations(annotations, selected_index=selected_index)

        rect_ids = _rects_by_index(canvas)
        oval_ids = _ovals_by_index(canvas)
        line_ids = _lines_by_index(canvas)

        if len(rect_ids) != 3:
            _check(f"3 rectangles drawn (got {len(rect_ids)})",
                   False, log=log)
            failed += 1
        else:
            _check("3 rectangles drawn", True, log=log)

        if len(oval_ids) != 3:
            _check(f"3 pose ovals drawn (got {len(oval_ids)})",
                   False, log=log)
            failed += 1
        else:
            _check("3 pose ovals drawn", True, log=log)

        if len(line_ids) != 3:
            _check(f"3 pose heading lines drawn (got {len(line_ids)})",
                   False, log=log)
            failed += 1
        else:
            _check("3 pose heading lines drawn", True, log=log)

        for i, rid in enumerate(rect_ids):
            outline = canvas.itemcget(rid, "outline")
            width = int(float(canvas.itemcget(rid, "width")))
            if i == selected_index:
                _check(
                    f"  rect[{i}] (selected) outline=red",
                    outline == AnnotationCanvas.REGION_OUTLINE_SELECTED,
                    detail=f"got {outline}",
                    log=log,
                )
                _check(
                    f"  rect[{i}] (selected) width={AnnotationCanvas.REGION_WIDTH_SELECTED}",
                    width == AnnotationCanvas.REGION_WIDTH_SELECTED,
                    detail=f"got {width}",
                    log=log,
                )
            else:
                _check(
                    f"  rect[{i}] (unselected) outline=blue",
                    outline == AnnotationCanvas.REGION_OUTLINE_DEFAULT,
                    detail=f"got {outline}",
                    log=log,
                )
                _check(
                    f"  rect[{i}] (unselected) width={AnnotationCanvas.REGION_WIDTH_DEFAULT}",
                    width == AnnotationCanvas.REGION_WIDTH_DEFAULT,
                    detail=f"got {width}",
                    log=log,
                )

        for i, oid in enumerate(oval_ids):
            outline = canvas.itemcget(oid, "outline")
            _check(
                f"  oval[{i}] pose outline=amber",
                outline == AnnotationCanvas.POSE_OUTLINE,
                detail=f"got {outline}",
                log=log,
            )

        selected_ann = annotations[selected_index]
        cx_expected, cy_expected = canvas._world_to_canvas(
            (selected_ann.region.x_min + selected_ann.region.x_max) / 2.0,
            (selected_ann.region.y_min + selected_ann.region.y_max) / 2.0,
        )
        sel_rect_id = rect_ids[selected_index]
        coords = canvas.coords(sel_rect_id)
        rect_cx = (coords[0] + coords[2]) / 2.0
        rect_cy = (coords[1] + coords[3]) / 2.0
        within = (
            abs(rect_cx - cx_expected) < 1.0
            and abs(rect_cy - cy_expected) < 1.0
        )
        _check(
            f"  selected rect centre matches expected world->canvas transform",
            within,
            detail=f"expected=({cx_expected:.2f}, {cy_expected:.2f}) "
                   f"got=({rect_cx:.2f}, {rect_cy:.2f})",
            log=log,
        )
        print()

    canvas.clear_overlays()
    canvas.render_annotations(annotations, selected_index=1)
    _check("overlay_item_ids populated after redraw",
           len(canvas.overlay_item_ids) == 9,
           detail=f"got {len(canvas.overlay_item_ids)}",
           log=log)

    try:
        root.destroy()
    except tk.TclError:
        pass

    passed = sum(1 for ok, _ in log if ok)
    print()
    print(f"summary: {passed}/{len(log)} checks passed")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
