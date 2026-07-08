"""Headless rendering test for AnnotationCanvas (Task 6).

Exercises every public method of
:class:`museum_pointing_selector_gui.canvas_renderer.AnnotationCanvas`
against the real museum map, the real semantic-map metadata, and the
real annotations. Saves its findings to stdout so the caller can
redirect them into the evidence file. Intended to be run under
``xvfb-run``.

Usage (from the package source root)::

    PYTHONPATH=src xvfb-run \\
        python3 src/museum_pointing_selector_gui/tests/test_canvas_render.py
"""

from __future__ import annotations

import os
import sys
import tkinter as tk
from pathlib import Path

# Allow running this file directly without installing the package.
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

from museum_pointing_selector_gui.canvas_renderer import (
    AnnotationCanvas,
    AnnotationCanvasError,
)
from museum_pointing_selector_gui.data_adapters import (
    ExhibitPose,
    ExhibitRegion,
    load_map_metadata,
    load_semantic_map,
)


PGM_PATH = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)


def _build_canvas(root: tk.Tk) -> AnnotationCanvas:
    canvas = AnnotationCanvas(root, width=800, height=600)
    canvas.pack(fill="both", expand=True)
    root.update_idletasks()
    root.update()
    return canvas


def main() -> int:
    notes: list[str] = []
    failed: list[str] = []

    def check(label: str, condition: bool, detail: str = "") -> None:
        if condition:
            notes.append(f"  OK   {label}{(' -- ' + detail) if detail else ''}")
        else:
            failed.append(label)
            notes.append(f"  FAIL {label}{(' -- ' + detail) if detail else ''}")

    root = tk.Tk()
    root.title("Task 6 canvas render test")
    try:
        canvas = _build_canvas(root)

        # ----- render_map: PGM + metadata -----
        metadata = load_map_metadata()
        notes.append(
            f"  meta: image={metadata.image_path!r} resolution={metadata.resolution} "
            f"origin={list(metadata.origin)}"
        )
        canvas.render_map(PGM_PATH, metadata)

        check("render_map: image item exists", canvas._map_item_id is not None)
        img_w, img_h = canvas.image_size
        check("render_map: image size positive", img_w > 0 and img_h > 0,
              detail=f"({img_w}x{img_h})")
        scale, offset_x, offset_y = canvas.fit_transform
        check("render_map: fit scale > 0", scale > 0.0,
              detail=f"scale={scale:.4f}")
        check("render_map: fits inside canvas",
              offset_x >= 0.0 and offset_y >= 0.0
              and offset_x + img_w * scale <= 800.0 + 1e-6
              and offset_y + img_h * scale <= 600.0 + 1e-6,
              detail=f"offset=({offset_x:.2f}, {offset_y:.2f}) "
                     f"scaled=({img_w*scale:.2f}x{img_h*scale:.2f})")
        check("render_map: map_image_path stored",
              canvas.map_image_path == PGM_PATH)

        # ----- render_annotations: 3 annotations, middle one selected -----
        annotations = [
            _mk_full("exhibit_001",
                     pose=(-1.80, 0.50, 0.0),
                     region=(-2.30, 0.25, -1.30, 0.75)),
            _mk_full("exhibit_002",
                     pose=(3.20, -2.50, 1.5708),
                     region=None),
            _mk_full("exhibit_003",
                     pose=(-4.00, -5.00, 3.1415),
                     region=(-4.50, -5.40, -3.50, -4.60)),
        ]
        canvas.render_annotations(annotations, selected_index=1)

        rect_ids = _items_of_type(canvas, "rectangle")
        oval_ids = _items_of_type(canvas, "oval")
        line_ids = _items_of_type(canvas, "line")
        check("render_annotations: 2 rectangles (exhibit_001, exhibit_003)",
              len(rect_ids) == 2, detail=f"got {len(rect_ids)}")
        check("render_annotations: 3 ovals (one per annotation)",
              len(oval_ids) == 3, detail=f"got {len(oval_ids)}")
        check("render_annotations: 3 pose heading lines (one per yaw)",
              len(line_ids) == 3, detail=f"got {len(line_ids)}")
        check("render_annotations: overlay_item_ids matches drawn items",
              len(canvas.overlay_item_ids) == len(rect_ids) + len(oval_ids) + len(line_ids),
              detail=f"overlay={len(canvas.overlay_item_ids)}")

        # Selected rect colour -- exhibit_001 is unselected (blue),
        # exhibit_003 is unselected (blue). The selected one is
        # exhibit_002 which has no region. So no rectangle should be
        # red. Re-render with a different selected index to exercise
        # the red path too.
        rect_colors = [canvas.itemcget(rid, "outline") for rid in rect_ids]
        check("render_annotations: unselected rects are blue",
              all(c == AnnotationCanvas.REGION_OUTLINE_DEFAULT for c in rect_colors),
              detail=f"colors={rect_colors}")

        # Re-render with the first region selected to exercise red.
        canvas.render_annotations(annotations, selected_index=0)
        rect_ids_after = _items_of_type(canvas, "rectangle")
        rect_colors_after = [canvas.itemcget(rid, "outline")
                             for rid in rect_ids_after]
        check("render_annotations: at least one red rect when selected",
              AnnotationCanvas.REGION_OUTLINE_SELECTED in rect_colors_after,
              detail=f"colors={rect_colors_after}")
        rect_widths = [int(float(canvas.itemcget(rid, "width")))
                       for rid in rect_ids_after]
        check("render_annotations: selected rect has thicker outline",
              AnnotationCanvas.REGION_WIDTH_SELECTED in rect_widths,
              detail=f"widths={rect_widths}")

        # ----- clear_overlays -----
        canvas.clear_overlays()
        check("clear_overlays: no rectangles remain",
              len(_items_of_type(canvas, "rectangle")) == 0)
        check("clear_overlays: no ovals remain",
              len(_items_of_type(canvas, "oval")) == 0)
        check("clear_overlays: no lines remain",
              len(_items_of_type(canvas, "line")) == 0)
        check("clear_overlays: overlay_item_ids is empty",
              canvas.overlay_item_ids == [])
        check("clear_overlays: image item still present",
              canvas._map_item_id is not None)

        # ----- re-render against cleared state -----
        canvas.render_annotations(annotations, selected_index=2)
        check("re-render after clear: rectangles redrawn",
              len(_items_of_type(canvas, "rectangle")) == 2)
        check("re-render after clear: ovals redrawn",
              len(_items_of_type(canvas, "oval")) == 3)
        check("re-render after clear: heading lines redrawn",
              len(_items_of_type(canvas, "line")) == 3)

        # ----- render_annotations(None) -----
        canvas.render_annotations(None)
        check("render_annotations(None): no overlays",
              canvas.overlay_item_ids == [])

        # ----- error handling -----
        raised: list[str] = []
        try:
            canvas.render_map(None, metadata)  # type: ignore[arg-type]
        except AnnotationCanvasError as exc:
            raised.append(f"pgm_path None -> {exc}")
        try:
            canvas.render_map(PGM_PATH, None)  # type: ignore[arg-type]
        except AnnotationCanvasError as exc:
            raised.append(f"map_metadata None -> {exc}")
        try:
            canvas.render_map("/no/such/file.pgm", metadata)
        except FileNotFoundError as exc:
            raised.append(f"missing file -> {exc}")
        try:
            canvas.render_annotations([1, 2, 3], selected_index="x")  # type: ignore[arg-type]
        except AnnotationCanvasError as exc:
            raised.append(f"bad selected_index -> {exc}")
        check("error handling: 4 expected exceptions raised",
              len(raised) == 4, detail="; ".join(raised) or "none raised")

        # ----- cross-check against the real semantic_map.yaml loader -----
        canvas.clear_overlays()
        real = load_semantic_map()
        canvas.render_annotations(real, selected_index=0)
        real_regions = sum(1 for a in real if a.region is not None)
        real_poses = sum(1 for a in real if a.pose is not None)
        real_yaws = sum(
            1
            for a in real
            if a.pose is not None and getattr(a.pose, 'yaw', None) is not None
        )
        check("real semantic map: regions count matches",
              len(_items_of_type(canvas, "rectangle")) == real_regions,
              detail=f"regions expected={real_regions} drawn={len(_items_of_type(canvas, 'rectangle'))}")
        check("real semantic map: pose ovals count matches",
              len(_items_of_type(canvas, "oval")) == real_poses,
              detail=f"poses expected={real_poses} drawn={len(_items_of_type(canvas, 'oval'))}")
        check("real semantic map: pose heading lines count matches",
              len(_items_of_type(canvas, "line")) == real_yaws,
              detail=f"yaw expected={real_yaws} drawn={len(_items_of_type(canvas, 'line'))}")

    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass

    print("Task 6 canvas render test")
    print("=" * 32)
    for line in notes:
        print(line)
    print()
    print(f"summary: {len(notes) - len(failed)}/{len(notes)} checks passed")
    if failed:
        print("FAILED:")
        for label in failed:
            print(f"  - {label}")
        return 1
    return 0


def _mk_full(
    exhibit_id: str,
    pose: tuple[float, float, float] | None,
    region: tuple[float, float, float, float] | None,
):
    """Build a minimal annotation-like object for the test."""
    from types import SimpleNamespace
    pose_obj = None
    if pose is not None:
        pose_obj = SimpleNamespace(x=pose[0], y=pose[1], yaw=pose[2])
    region_obj = None
    if region is not None:
        region_obj = SimpleNamespace(
            x_min=region[0], y_min=region[1], x_max=region[2], y_max=region[3]
        )
    return SimpleNamespace(
        id=exhibit_id,
        frame="map",
        label=exhibit_id,
        pose=pose_obj,
        region=region_obj,
    )


def _items_of_type(canvas: AnnotationCanvas, kind: str) -> list[int]:
    """Return canvas item IDs whose ``type()`` equals ``kind``.

    Tk's :meth:`find_withtag` matches against *tags* assigned to
    items, not against their underlying type, so we have to walk
    every item and ask the canvas for its type explicitly.
    """
    return [iid for iid in canvas.find_all() if canvas.type(iid) == kind]


if __name__ == "__main__":
    raise SystemExit(main())
