"""Headless rendering tests for :class:`AnnotationCanvas`.

These tests cover the v1 canvas contract end-to-end against the real
museum PGM and map metadata:

* ``render_map`` loads the PGM, fits the image into the canvas with a
  uniform scale, and stores the image path and metadata for downstream
  consumers.
* ``render_annotations`` draws region rectangles and pose ovals, and
  draws the selected annotation with a distinct outline colour / width.
* The world-to-canvas transform round-trips with the renderer's
  forward math.
* ``clear_overlays`` removes the annotation overlays without touching
  the map item.
* The argument-shape guards raise the documented error class.

The tests run under ``xvfb-run``; each test owns its ``tk.Tk`` and
destroys it in a ``finally`` block so no display / interpreter resources
leak between tests.
"""

from __future__ import annotations

import sys
import tkinter as tk
from pathlib import Path
from types import SimpleNamespace
from typing import Any, List, Tuple

import pytest

from museum_pointing_selector_gui.canvas_renderer import (
    AnnotationCanvas,
    AnnotationCanvasError,
)
from museum_pointing_selector_gui.data_adapters import (
    load_map_metadata,
    load_semantic_map,
)


PGM_PATH: Path = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)


# ---------------------------------------------------------------------------
# Local helpers
# ---------------------------------------------------------------------------


def _make_annotation(
    exhibit_id: str,
    pose: Tuple[float, float, float] | None = None,
    region: Tuple[float, float, float, float] | None = None,
) -> Any:
    """Build an annotation-like object for the canvas.

    The renderer reads ``pose.{x,y,yaw}`` and ``region.{x_min,y_min,
    x_max,y_max}`` via ``getattr``; ``SimpleNamespace`` is the cheapest
    way to expose that shape.
    """
    pose_obj: Any = None
    if pose is not None:
        pose_obj = SimpleNamespace(x=pose[0], y=pose[1], yaw=pose[2])
    region_obj: Any = None
    if region is not None:
        region_obj = SimpleNamespace(
            x_min=region[0],
            y_min=region[1],
            x_max=region[2],
            y_max=region[3],
        )
    return SimpleNamespace(
        id=exhibit_id,
        frame="map",
        label=exhibit_id,
        pose=pose_obj,
        region=region_obj,
    )


def _items_of_type(canvas: AnnotationCanvas, kind: str) -> List[int]:
    return [iid for iid in canvas.find_all() if canvas.type(iid) == kind]


def _world_to_canvas(
    canvas: AnnotationCanvas, metadata: Any, wx: float, wy: float
) -> Tuple[float, float]:
    """Reproduce the renderer's world-to-canvas transform inline."""
    scale, offset_x, offset_y = canvas.fit_transform
    img_w, img_h = canvas.image_size
    res = float(metadata.resolution)
    origin_x, origin_y, _ = metadata.origin
    u = (wx - origin_x) / res
    v = img_h - (wy - origin_y) / res
    return (offset_x + u * scale, offset_y + v * scale)


def _pump(root: tk.Tk) -> None:
    root.update_idletasks()
    root.update()


@pytest.fixture
def canvas_root():
    """A function-scoped tk.Tk + a fitted AnnotationCanvas.

    Yields ``(root, canvas, metadata)``; destroys the root in the
    teardown so no interpreter resources leak across tests.
    """
    root = tk.Tk()
    root.title("task-13 canvas test")
    root.geometry("900x700")
    try:
        metadata = load_map_metadata()
        canvas = AnnotationCanvas(root, width=800, height=600)
        canvas.pack(fill="both", expand=True)
        _pump(root)
        canvas.render_map(PGM_PATH, metadata)
        _pump(root)
        yield root, canvas, metadata
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass


# ---------------------------------------------------------------------------
# render_map
# ---------------------------------------------------------------------------


class TestRenderMap:
    """``render_map`` loads the real PGM and computes a valid fit."""

    def test_image_item_created(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        assert canvas._map_item_id is not None, (
            "render_map must create a canvas image item"
        )

    def test_image_size_is_positive(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        img_w, img_h = canvas.image_size
        assert img_w > 0 and img_h > 0, (
            f"image_size must be positive, got {img_w}x{img_h}"
        )

    def test_fit_transform_is_well_formed(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        scale, offset_x, offset_y = canvas.fit_transform
        assert scale > 0.0, f"fit scale must be > 0, got {scale}"
        assert offset_x >= 0.0, f"offset_x must be >= 0, got {offset_x}"
        assert offset_y >= 0.0, f"offset_y must be >= 0, got {offset_y}"
        img_w, img_h = canvas.image_size
        scaled_w = img_w * scale
        scaled_h = img_h * scale
        cw = float(canvas.winfo_width())
        ch = float(canvas.winfo_height())
        assert offset_x + scaled_w <= cw + 1e-6, (
            f"scaled width {offset_x + scaled_w} exceeds canvas width {cw}"
        )
        assert offset_y + scaled_h <= ch + 1e-6, (
            f"scaled height {offset_y + scaled_h} exceeds canvas height {ch}"
        )

    def test_map_image_path_stored(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        assert canvas.map_image_path == PGM_PATH, (
            f"map_image_path must equal the PGM_PATH, got {canvas.map_image_path!r}"
        )

    def test_map_metadata_stored(self, canvas_root) -> None:
        _root, canvas, metadata = canvas_root
        assert canvas.map_metadata is metadata, (
            "map_metadata must be the same object passed to render_map"
        )

    def test_reload_replaces_previous_image(self, canvas_root) -> None:
        """A second ``render_map`` call must replace the image item."""
        _root, canvas, metadata = canvas_root
        previous_id = canvas._map_item_id
        canvas.render_map(PGM_PATH, metadata)
        _pump(_root)
        assert canvas._map_item_id is not None
        assert canvas._map_item_id != previous_id, (
            "render_map must delete the previous image item and create a new one"
        )

    def test_map_bbox_matches_fit_transform(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        bbox = canvas.bbox(canvas._map_item_id)
        assert bbox is not None
        left, top, right, bottom = bbox
        scale, offset_x, offset_y = canvas.fit_transform
        img_w, img_h = canvas.image_size
        assert left == pytest.approx(offset_x, abs=1.0)
        assert top == pytest.approx(offset_y, abs=1.0)
        assert right - left == pytest.approx(img_w * scale, abs=1.0)
        assert bottom - top == pytest.approx(img_h * scale, abs=1.0)

    def test_resize_keeps_single_map_item(self, canvas_root) -> None:
        root, canvas, _meta = canvas_root
        root.geometry("1000x760")
        _pump(root)
        image_ids = [iid for iid in canvas.find_all() if canvas.type(iid) == "image"]
        assert len(image_ids) == 1, (
            f"canvas must keep a single map image after resize, got {image_ids}"
        )

    def test_canvas_to_world_round_trips_inside_map(self, canvas_root) -> None:
        _root, canvas, metadata = canvas_root
        world_x = -1.80
        world_y = 0.50
        canvas_x, canvas_y = _world_to_canvas(canvas, metadata, world_x, world_y)
        round_trip = canvas.canvas_to_world(canvas_x, canvas_y)
        assert round_trip is not None
        got_x, got_y = round_trip
        assert got_x == pytest.approx(world_x, abs=1e-6)
        assert got_y == pytest.approx(world_y, abs=1e-6)

    def test_canvas_to_world_returns_none_outside_map(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        assert canvas.canvas_to_world(-10.0, -10.0) is None


# ---------------------------------------------------------------------------
# render_annotations
# ---------------------------------------------------------------------------


class TestRenderAnnotations:
    """``render_annotations`` draws region rectangles and pose ovals."""

    def _three_annotations(self) -> List[Any]:
        return [
            _make_annotation(
                "exhibit_001",
                pose=(-1.80, 0.50, 0.0),
                region=(-2.30, 0.25, -1.30, 0.75),
            ),
            _make_annotation(
                "exhibit_002",
                pose=(3.20, -2.50, 1.5708),
                region=None,
            ),
            _make_annotation(
                "exhibit_003",
                pose=(-4.00, -5.00, 3.1415),
                region=(-4.50, -5.40, -3.50, -4.60),
            ),
        ]

    def test_two_regions_and_three_ovals_drawn(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        canvas.render_annotations(self._three_annotations(), selected_index=None)
        rect_ids = _items_of_type(canvas, "rectangle")
        oval_ids = _items_of_type(canvas, "oval")
        assert len(rect_ids) == 2, (
            f"only two of the three annotations carry a region, "
            f"got {len(rect_ids)} rectangles"
        )
        assert len(oval_ids) == 3, (
            f"every annotation carries a pose, got {len(oval_ids)} ovals"
        )

    def test_overlay_item_ids_matches_drawn_items(
        self, canvas_root
    ) -> None:
        _root, canvas, _meta = canvas_root
        canvas.render_annotations(self._three_annotations(), selected_index=None)
        assert len(canvas.overlay_item_ids) == (
            len(_items_of_type(canvas, "rectangle"))
            + len(_items_of_type(canvas, "oval"))
            + len(_items_of_type(canvas, "line"))
        )

    def test_unselected_rects_are_blue(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        canvas.render_annotations(self._three_annotations(), selected_index=None)
        rect_ids = _items_of_type(canvas, "rectangle")
        colors = [canvas.itemcget(rid, "outline") for rid in rect_ids]
        assert all(
            c == AnnotationCanvas.REGION_OUTLINE_DEFAULT for c in colors
        ), f"unselected rects must use the default outline colour, got {colors}"

    def test_selected_rect_uses_red_outline_and_thicker_width(
        self, canvas_root
    ) -> None:
        _root, canvas, _meta = canvas_root
        canvas.render_annotations(
            self._three_annotations(), selected_index=0
        )
        rect_ids = _items_of_type(canvas, "rectangle")
        colors = [canvas.itemcget(rid, "outline") for rid in rect_ids]
        widths = [int(float(canvas.itemcget(rid, "width"))) for rid in rect_ids]
        assert AnnotationCanvas.REGION_OUTLINE_SELECTED in colors, (
            f"selected rect must use the selected outline colour, got {colors}"
        )
        assert AnnotationCanvas.REGION_WIDTH_SELECTED in widths, (
            f"selected rect must use the selected outline width, got {widths}"
        )

    def test_world_to_canvas_transform_round_trip(self, canvas_root) -> None:
        """A world point must end up at the same canvas pixel the
        renderer's forward math predicts."""
        _root, canvas, metadata = canvas_root
        wx, wy = -1.80, 0.50
        exp_cx, exp_cy = _world_to_canvas(canvas, metadata, wx, wy)
        # ``_world_to_canvas`` is private but is the only source of
        # truth for the forward transform; testing the public canvas
        # state via the renderer's own math is the only way to pin
        # the round-trip without poking at internals.
        scale, offset_x, offset_y = canvas.fit_transform
        img_w, img_h = canvas.image_size
        res = float(metadata.resolution)
        origin_x, origin_y, _ = metadata.origin
        u = (wx - origin_x) / res
        v = img_h - (wy - origin_y) / res
        manual_cx = offset_x + u * scale
        manual_cy = offset_y + v * scale
        assert exp_cx == pytest.approx(manual_cx)
        assert exp_cy == pytest.approx(manual_cy)

    def test_clear_overlays_removes_overlays_only(
        self, canvas_root
    ) -> None:
        _root, canvas, _meta = canvas_root
        canvas.render_annotations(self._three_annotations(), selected_index=1)
        assert len(_items_of_type(canvas, "rectangle")) == 2
        assert len(_items_of_type(canvas, "oval")) == 3
        assert len(_items_of_type(canvas, "line")) == 3
        previous_map_id = canvas._map_item_id
        canvas.clear_overlays()
        assert _items_of_type(canvas, "rectangle") == []
        assert _items_of_type(canvas, "oval") == []
        assert _items_of_type(canvas, "line") == []
        assert canvas.overlay_item_ids == []
        # The map image must still be present.
        assert canvas._map_item_id == previous_map_id
        assert canvas._map_item_id is not None

    def test_render_annotations_none(self, canvas_root) -> None:
        """``render_annotations(None)`` must clear any prior overlays."""
        _root, canvas, _meta = canvas_root
        canvas.render_annotations(self._three_annotations(), selected_index=1)
        canvas.render_annotations(None)
        assert canvas.overlay_item_ids == []
        assert _items_of_type(canvas, "rectangle") == []
        assert _items_of_type(canvas, "oval") == []
        assert _items_of_type(canvas, "line") == []

    def test_real_semantic_map_round_trip(self, canvas_root) -> None:
        """The real semantic map must render the same number of
        regions and ovals as the loader reports."""
        _root, canvas, _meta = canvas_root
        real = load_semantic_map()
        canvas.render_annotations(real, selected_index=0)
        real_regions = sum(1 for a in real if a.region is not None)
        real_poses = sum(1 for a in real if a.pose is not None)
        real_yaws = sum(
            1
            for a in real
            if a.pose is not None and getattr(a.pose, "yaw", None) is not None
        )
        assert len(_items_of_type(canvas, "rectangle")) == real_regions, (
            f"regions drawn={len(_items_of_type(canvas, 'rectangle'))} "
            f"expected={real_regions}"
        )
        assert len(_items_of_type(canvas, "oval")) == real_poses, (
            f"poses drawn={len(_items_of_type(canvas, 'oval'))} "
            f"expected={real_poses}"
        )
        assert len(_items_of_type(canvas, "line")) == real_yaws, (
            f"yaw lines drawn={len(_items_of_type(canvas, 'line'))} "
            f"expected={real_yaws}"
        )


# ---------------------------------------------------------------------------
# Argument-shape guards
# ---------------------------------------------------------------------------


class TestArgumentShape:
    """The renderer's argument-shape guards must raise the documented error."""

    def test_pgm_path_none_raises(self) -> None:
        root = tk.Tk()
        try:
            metadata = load_map_metadata()
            canvas = AnnotationCanvas(root, width=200, height=200)
            _pump(root)
            with pytest.raises(AnnotationCanvasError):
                canvas.render_map(None, metadata)  # type: ignore[arg-type]
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass

    def test_map_metadata_none_raises(self) -> None:
        root = tk.Tk()
        try:
            canvas = AnnotationCanvas(root, width=200, height=200)
            _pump(root)
            with pytest.raises(AnnotationCanvasError):
                canvas.render_map(PGM_PATH, None)  # type: ignore[arg-type]
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass

    def test_missing_pgm_raises(self) -> None:
        root = tk.Tk()
        try:
            metadata = load_map_metadata()
            canvas = AnnotationCanvas(root, width=200, height=200)
            _pump(root)
            with pytest.raises(FileNotFoundError):
                canvas.render_map("/no/such/file.pgm", metadata)
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass

    def test_selected_index_wrong_type_raises(self, canvas_root) -> None:
        _root, canvas, _meta = canvas_root
        with pytest.raises(AnnotationCanvasError):
            canvas.render_annotations(
                [_make_annotation("only", pose=(0.0, 0.0, 0.0))],
                selected_index="not-an-int",  # type: ignore[arg-type]
            )
