"""Tk canvas renderer for the museum annotator GUI.

This module wraps :class:`tkinter.Canvas` and owns the visual side of
the map / annotation editor:

* loads the museum PGM into a :class:`tk.PhotoImage` (no Pillow),
* fits the image into the canvas with a uniform scale factor (no
  distortion, integer or fractional),
* draws the existing region rectangles and pose markers from a list of
  :class:`museum_pointing_selector.annotation_loader.ExhibitAnnotation`,
* supports a visual selection state (the selected annotation is drawn
  with a distinct outline colour and width),
* stores the canvas item IDs of every overlay so they can be cleared
  or redrawn in place.

v1 scope
--------

This module is the **render-only** half of the editor. It does **not**
implement:

* pan / zoom (deferred to a later task),
* mouse interaction (the canvas does not yet bind
  ``<Button-1>`` / ``<B1-Motion>`` -- Task 9 owns that seam),
* edit / delete / save of annotations (also later tasks),
* any I/O. The caller is responsible for loading the map metadata and
  the annotations and for handing them to this renderer.

Public surface
--------------

* :class:`AnnotationCanvas` - the only public class. Subclasses
  :class:`tk.Canvas` so callers can use it wherever they would use a
  plain canvas.
* :class:`AnnotationCanvasError` - raised on argument-shape problems
  so the GUI's error surface stays consistent with the adapter
  modules.

Coordinate convention
---------------------

The renderer follows the ROS 2 navigation map convention:

* the PGM origin is the **top-left** pixel, ``u`` grows right,
  ``v`` grows down,
* a world point ``(world_x, world_y)`` maps to a pixel
  ``(u, v)`` with

      u = (world_x - origin_x) / resolution
      v = img_h - (world_y - origin_y) / resolution

  where ``origin = [origin_x, origin_y, theta]`` and ``resolution``
  come from the map metadata. The renderer reads them from
  :class:`museum_pointing_selector_gui.data_adapters.MapMetadata` and
  never re-implements the formula itself.
* canvas coordinates add a uniform scale factor and a centering
  offset so the image always fits inside the visible area.
"""

from __future__ import annotations

import math
import tkinter as tk
from pathlib import Path
from typing import Any, Iterable, List, Optional, Tuple, Union

from .exhibit_geometry import exhibit_box_corners, exhibit_box_from_metadata


# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------


class AnnotationCanvasError(ValueError):
    """Raised for argument-shape problems on the renderer's public API.

    Inherits from :class:`ValueError` so callers that prefer a broad
    ``except ValueError`` for the adapter layer keep working. The GUI
    can therefore surface a single error type for "the renderer
    rejected my input".
    """


# ---------------------------------------------------------------------------
# Class
# ---------------------------------------------------------------------------


class AnnotationCanvas(tk.Canvas):
    """``tk.Canvas`` subclass that renders the museum map and overlays.

    Parameters
    ----------
    master:
        Standard Tk parent widget.
    **kwargs:
        Forwarded verbatim to :class:`tk.Canvas`. The defaults below
        are applied *only* if the caller did not already provide the
        same option, so power users can override the colour, size or
        highlight on a per-instance basis.

        ``bg``           -- canvas background (default ``"#222222"``).
        ``width``        -- initial canvas width in pixels (default 800).
        ``height``       -- initial canvas height in pixels (default 600).
        ``highlightthickness`` -- default 0 (no Tk focus ring).

    Visual style is fixed in v1. Constants on the class double as
    documentation of the chosen colour palette and can be overridden
    by subclassing.
    """

    # --- visual constants (override by subclassing) -----------------------

    BG_COLOR: str = "#222222"

    REGION_OUTLINE_DEFAULT: str = "#3b82f6"     # blue
    REGION_OUTLINE_SELECTED: str = "#ef4444"    # red
    REGION_FILL: str = ""

    REGION_WIDTH_DEFAULT: int = 2
    REGION_WIDTH_SELECTED: int = 3

    POSE_OUTLINE: str = "#fbbf24"               # amber
    POSE_FILL: str = "#fbbf24"
    POSE_RADIUS: int = 5
    POSE_HEADING: str = "#f59e0b"
    POSE_HEADING_WIDTH: int = 2
    POSE_HEADING_LENGTH: int = 24
    PREVIEW_OUTLINE: str = "#f97316"
    PREVIEW_FILL: str = "#f97316"
    PREVIEW_HEADING: str = "#ea580c"
    ROBOT_OUTLINE: str = "#22c55e"
    ROBOT_FILL: str = "#22c55e"
    ROBOT_HEADING: str = "#15803d"
    ROBOT_RADIUS: int = 7

    MIN_VISIBLE_DIM: int = 1

    # --- state -------------------------------------------------------------

    _source_photo: Optional[tk.PhotoImage]
    _photo: Optional[tk.PhotoImage]
    _map_item_id: Optional[int]
    _map_image_path: Optional[Path]
    _map_metadata: Any
    _img_w: int
    _img_h: int

    _scale: float
    _offset_x: float
    _offset_y: float
    _has_fit: bool

    _origin_x: float
    _origin_y: float
    _resolution: float

    _overlay_item_ids: List[int]
    _annotations: List[Any]
    _selected_index: Optional[int]

    def __init__(self, master: Optional[tk.Misc] = None, **kwargs: Any) -> None:
        kwargs.setdefault("bg", self.BG_COLOR)
        kwargs.setdefault("width", 800)
        kwargs.setdefault("height", 600)
        kwargs.setdefault("highlightthickness", 0)
        super().__init__(master, **kwargs)

        # Image state.
        self._source_photo = None
        self._photo = None
        self._map_item_id = None
        self._map_image_path = None
        self._map_metadata = None
        self._img_w = 0
        self._img_h = 0

        # Fit transform.
        self._scale = 1.0
        self._offset_x = 0.0
        self._offset_y = 0.0
        self._has_fit = False

        # Cached map transform inputs.
        self._origin_x = 0.0
        self._origin_y = 0.0
        self._resolution = 1.0

        # Overlay state.
        self._overlay_item_ids = []
        self._annotations = []
        self._selected_index = None
        self._robot_pose = None
        self._robot_overlay_item_ids: List[int] = []
        self._preview_pose: Optional[Tuple[float, float, Optional[float]]] = None
        self._preview_overlay_item_ids: List[int] = []

        self.bind("<Configure>", self._on_configure)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def render_map(
        self,
        pgm_path: Union[str, Path],
        map_metadata: Any,
    ) -> None:
        """Render the PGM map image on the canvas with uniform scaling.

        Parameters
        ----------
        pgm_path:
            Absolute or relative path to a PGM file readable by
            :class:`tk.PhotoImage`. The file must exist; missing
            files raise :class:`FileNotFoundError` (a Python built-in)
            so the GUI's existing error reporter can decide how to
            surface it.
        map_metadata:
            Object exposing ``resolution`` (metres per pixel) and
            ``origin`` (a sequence whose first two elements are
            ``origin_x, origin_y`` in metres). The
            :class:`museum_pointing_selector_gui.data_adapters.MapMetadata`
            dataclass returned by :func:`load_map_metadata` satisfies
            this contract out of the box.

        Notes
        -----
        Calling :meth:`render_map` clears any previously drawn
        annotation overlays and redraws the last rendered annotation
        set against the new map. This is intentional: the map and
        the annotations always share a single frame, so changing the
        map invalidates the overlays.
        """
        if pgm_path is None or not isinstance(pgm_path, (str, Path)):
            raise AnnotationCanvasError(
                f"render_map: pgm_path must be str or Path, "
                f"got {type(pgm_path).__name__}"
            )
        if map_metadata is None:
            raise AnnotationCanvasError("render_map: map_metadata is required")

        resolution = getattr(map_metadata, "resolution", None)
        origin = getattr(map_metadata, "origin", None)
        if not isinstance(resolution, (int, float)) or isinstance(resolution, bool):
            raise AnnotationCanvasError(
                f"render_map: map_metadata.resolution must be a number, "
                f"got {resolution!r}"
            )
        if not math.isfinite(float(resolution)) or float(resolution) <= 0.0:
            raise AnnotationCanvasError(
                f"render_map: map_metadata.resolution must be finite and > 0, "
                f"got {resolution!r}"
            )
        if not isinstance(origin, (list, tuple)) or len(origin) < 2:
            raise AnnotationCanvasError(
                f"render_map: map_metadata.origin must be a 2- or 3-element "
                f"sequence, got {origin!r}"
            )
        try:
            origin_x = float(origin[0])
            origin_y = float(origin[1])
        except (TypeError, ValueError) as exc:
            raise AnnotationCanvasError(
                f"render_map: map_metadata.origin must contain numbers, "
                f"got {origin!r}"
            ) from exc
        if not (math.isfinite(origin_x) and math.isfinite(origin_y)):
            raise AnnotationCanvasError(
                f"render_map: map_metadata.origin must be finite, got {origin!r}"
            )

        path = Path(pgm_path).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"render_map: PGM image not found: {path}")

        try:
            photo = tk.PhotoImage(file=str(path))
        except tk.TclError as exc:
            raise AnnotationCanvasError(
                f"render_map: tk.PhotoImage could not load {path}: {exc}"
            ) from exc

        self._delete_map_item()
        self._clear_overlay_items()
        self._clear_robot_overlay_items()
        self._clear_preview_overlay_items()
        self._robot_pose = None
        self._preview_pose = None

        self._source_photo = photo
        self._photo = photo
        self._map_image_path = path
        self._map_metadata = map_metadata
        self._img_w = int(photo.width())
        self._img_h = int(photo.height())
        self._origin_x = origin_x
        self._origin_y = origin_y
        self._resolution = float(resolution)

        self._refit_and_place_image()
        self._redraw_annotations()

    def render_annotations(
        self,
        annotations: Optional[Iterable[Any]],
        selected_index: Optional[int] = None,
    ) -> None:
        """Render region rectangles and pose markers for ``annotations``.

        Parameters
        ----------
        annotations:
            Iterable of :class:`ExhibitAnnotation`-like objects. Each
            object may expose ``region`` (with ``x_min``, ``y_min``,
            ``x_max``, ``y_max``) and / or ``pose`` (with ``x``,
            ``y``). Missing fields on individual annotations are
            silently skipped, matching the validator's "at least one
            of pose/region" rule.
        selected_index:
            Zero-based position in ``annotations`` (i.e. the index in
            the list materialised from the iterable) that should be
            drawn with the "selected" style. ``None`` (the default)
            means "nothing is selected".

        The list is materialised once and the items are drawn in
        iteration order, so the caller can pass a generator.
        """
        if annotations is None:
            materialised: List[Any] = []
        else:
            try:
                materialised = list(annotations)
            except TypeError as exc:
                raise AnnotationCanvasError(
                    f"render_annotations: annotations must be iterable, "
                    f"got {type(annotations).__name__}"
                ) from exc

        if selected_index is not None and not isinstance(selected_index, int):
            raise AnnotationCanvasError(
                f"render_annotations: selected_index must be int or None, "
                f"got {type(selected_index).__name__}"
            )

        self._annotations = materialised
        self._selected_index = selected_index
        self._redraw_annotations()

    def clear_overlays(self) -> None:
        """Remove every annotation overlay from the canvas.

        The map image is left untouched. The internal annotation
        cache is also cleared, so the next :meth:`render_annotations`
        call starts from a known empty state.
        """
        self._clear_overlay_items()
        self._clear_robot_overlay_items()
        self._annotations = []
        self._selected_index = None

    def set_robot_pose(
        self,
        world_x: Optional[float],
        world_y: Optional[float],
        yaw: Optional[float],
    ) -> None:
        if world_x is None or world_y is None or yaw is None:
            self._robot_pose = None
            self._clear_robot_overlay_items()
            return
        self._robot_pose = (float(world_x), float(world_y), float(yaw))
        self._redraw_robot_pose()

    def set_pose_preview(
        self,
        world_x: Optional[float],
        world_y: Optional[float],
        yaw: Optional[float],
    ) -> None:
        if world_x is None or world_y is None:
            self._preview_pose = None
            self._clear_preview_overlay_items()
            return
        yaw_value: Optional[float] = None
        if yaw is not None:
            try:
                yaw_float = float(yaw)
            except (TypeError, ValueError):
                yaw_float = None
            if yaw_float is not None and math.isfinite(yaw_float):
                yaw_value = yaw_float
        self._preview_pose = (float(world_x), float(world_y), yaw_value)
        self._redraw_preview_pose()

    # ------------------------------------------------------------------
    # Read-only accessors (handy for tests and for future mouse code)
    # ------------------------------------------------------------------

    @property
    def map_image_path(self) -> Optional[Path]:
        """The PGM path passed to the most recent :meth:`render_map`."""
        return self._map_image_path

    @property
    def map_metadata(self) -> Any:
        """The map metadata passed to the most recent :meth:`render_map`."""
        return self._map_metadata

    @property
    def image_size(self) -> Tuple[int, int]:
        """``(width, height)`` of the loaded PGM in raw pixels, or ``(0, 0)``."""
        return self._img_w, self._img_h

    @property
    def fit_transform(self) -> Tuple[float, float, float]:
        """``(scale, offset_x, offset_y)`` of the current fit, or
        ``(1.0, 0.0, 0.0)`` if no map has been rendered yet."""
        return self._scale, self._offset_x, self._offset_y

    def canvas_to_world(
        self, canvas_x: float, canvas_y: float
    ) -> Optional[Tuple[float, float]]:
        if not self._has_fit or self._map_metadata is None:
            return None

        try:
            cx = float(canvas_x)
            cy = float(canvas_y)
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(cx) and math.isfinite(cy)):
            return None
        if not math.isfinite(self._scale) or self._scale <= 0.0:
            return None
        if self._img_w <= 0 or self._img_h <= 0:
            return None

        u = (cx - self._offset_x) / self._scale
        v = (cy - self._offset_y) / self._scale
        if u < 0.0 or u > float(self._img_w) or v < 0.0 or v > float(self._img_h):
            return None

        world_x = u * self._resolution + self._origin_x
        world_y = (self._img_h - v) * self._resolution + self._origin_y
        if not (math.isfinite(world_x) and math.isfinite(world_y)):
            return None
        return world_x, world_y

    @property
    def overlay_item_ids(self) -> List[int]:
        """The canvas item IDs of every currently drawn overlay.

        Returned as a copy -- callers may mutate the list freely
        without affecting the canvas.
        """
        return list(self._overlay_item_ids)

    @property
    def selected_index(self) -> Optional[int]:
        """The most recent ``selected_index`` passed to
        :meth:`render_annotations`, or ``None``."""
        return self._selected_index

    # ------------------------------------------------------------------
    # Internal: fit + draw
    # ------------------------------------------------------------------

    def _on_configure(self, event: tk.Event) -> None:
        if self._photo is None or not self._has_fit:
            return
        new_scale, new_offset_x, new_offset_y = self._compute_fit(
            int(event.width), int(event.height), self._img_w, self._img_h
        )
        if (
            abs(new_scale - self._scale) < 1e-9
            and abs(new_offset_x - self._offset_x) < 1e-9
            and abs(new_offset_y - self._offset_y) < 1e-9
        ):
            return
        self._scale = new_scale
        self._offset_x = new_offset_x
        self._offset_y = new_offset_y
        self._refit_and_place_image()
        self._redraw_annotations()
        self._redraw_robot_pose()
        self._redraw_preview_pose()

    def _compute_fit(
        self,
        canvas_w: int,
        canvas_h: int,
        img_w: int,
        img_h: int,
    ) -> Tuple[float, float, float]:
        if canvas_w <= self.MIN_VISIBLE_DIM or canvas_h <= self.MIN_VISIBLE_DIM:
            return 1.0, 0.0, 0.0
        if img_w <= 0 or img_h <= 0:
            return 1.0, 0.0, 0.0
        scale = self._quantize_scale(min(canvas_w / img_w, canvas_h / img_h))
        scaled_w = img_w * scale
        scaled_h = img_h * scale
        offset_x = (canvas_w - scaled_w) / 2.0
        offset_y = (canvas_h - scaled_h) / 2.0
        return scale, offset_x, offset_y

    def _quantize_scale(self, scale: float) -> float:
        if not math.isfinite(scale) or scale <= 0.0:
            return 1.0
        if scale >= 1.0:
            return max(1.0, math.floor(scale * 2.0) / 2.0)
        shrink = max(1, math.ceil(1.0 / scale))
        return 1.0 / float(shrink)

    def _scaled_photo_for_fit(self, scale: float) -> tk.PhotoImage:
        assert self._source_photo is not None
        if abs(scale - 1.0) < 1e-9:
            return self._source_photo
        if scale >= 1.0:
            numerator = max(1, int(round(scale * 2.0)))
            if numerator % 2 == 0:
                factor = numerator // 2
                return self._source_photo.zoom(factor, factor)
            return self._source_photo.zoom(numerator, numerator).subsample(2, 2)
        shrink = max(1, int(round(1.0 / scale)))
        return self._source_photo.subsample(shrink, shrink)

    def _refit_and_place_image(self) -> None:
        assert self._source_photo is not None
        canvas_w = max(int(self.winfo_width()), self.MIN_VISIBLE_DIM)
        canvas_h = max(int(self.winfo_height()), self.MIN_VISIBLE_DIM)
        self._scale, self._offset_x, self._offset_y = self._compute_fit(
            canvas_w, canvas_h, self._img_w, self._img_h
        )
        self._has_fit = True
        self._photo = self._scaled_photo_for_fit(self._scale)
        self._delete_map_item()
        self._map_item_id = self.create_image(
            self._offset_x,
            self._offset_y,
            image=self._photo,
            anchor="nw",
        )

    def _delete_map_item(self) -> None:
        if self._map_item_id is None:
            return
        try:
            self.delete(self._map_item_id)
        except tk.TclError:
            pass
        self._map_item_id = None

    def _clear_overlay_items(self) -> None:
        for item_id in self._overlay_item_ids:
            try:
                self.delete(item_id)
            except tk.TclError:
                pass
        self._overlay_item_ids = []

    def _clear_robot_overlay_items(self) -> None:
        for item_id in self._robot_overlay_item_ids:
            try:
                self.delete(item_id)
            except tk.TclError:
                pass
        self._robot_overlay_item_ids = []

    def _clear_preview_overlay_items(self) -> None:
        for item_id in self._preview_overlay_item_ids:
            try:
                self.delete(item_id)
            except tk.TclError:
                pass
        self._preview_overlay_item_ids = []

    def _redraw_annotations(self) -> None:
        self._clear_overlay_items()
        if not self._has_fit or self._map_metadata is None:
            return
        if not self._annotations:
            return

        for index, annotation in enumerate(self._annotations):
            self._draw_annotation(index, annotation)

    def _redraw_robot_pose(self) -> None:
        self._clear_robot_overlay_items()
        if not self._has_fit or self._map_metadata is None:
            return
        if self._robot_pose is None:
            return
        world_x, world_y, yaw = self._robot_pose
        cx, cy = self._world_to_canvas(world_x, world_y)
        radius = self.ROBOT_RADIUS
        body_id = self.create_oval(
            cx - radius,
            cy - radius,
            cx + radius,
            cy + radius,
            outline=self.ROBOT_OUTLINE,
            fill=self.ROBOT_FILL,
            width=2,
        )
        heading_len = float(radius * 2)
        heading_x = cx + math.cos(yaw) * heading_len
        heading_y = cy - math.sin(yaw) * heading_len
        heading_id = self.create_line(
            cx,
            cy,
            heading_x,
            heading_y,
            fill=self.ROBOT_HEADING,
            width=3,
            arrow='last',
        )
        self._robot_overlay_item_ids.extend([body_id, heading_id])

    def _redraw_preview_pose(self) -> None:
        self._clear_preview_overlay_items()
        if not self._has_fit or self._map_metadata is None:
            return
        if self._preview_pose is None:
            return
        world_x, world_y, yaw = self._preview_pose
        self._preview_overlay_item_ids.extend(
            self._draw_pose_marker(
                x=world_x,
                y=world_y,
                yaw=yaw,
                outline=self.PREVIEW_OUTLINE,
                fill=self.PREVIEW_FILL,
                heading_color=self.PREVIEW_HEADING,
                heading_length=self.POSE_HEADING_LENGTH,
            )
        )

    def _draw_annotation(self, index: int, annotation: Any) -> None:
        is_selected = (index == self._selected_index)
        metadata = getattr(annotation, "metadata", None)
        box = exhibit_box_from_metadata(metadata)
        region = getattr(annotation, "region", None)
        if box is not None:
            self._draw_exhibit_box(box, is_selected)
        elif region is not None:
            self._draw_region(region, is_selected)
        pose = getattr(annotation, "pose", None)
        if pose is not None:
            self._draw_pose(pose)

    def _draw_exhibit_box(self, box: Any, is_selected: bool) -> None:
        try:
            corners = exhibit_box_corners(box)
        except Exception:
            return
        canvas_points: List[float] = []
        for world_x, world_y in corners:
            if not (math.isfinite(world_x) and math.isfinite(world_y)):
                return
            canvas_x, canvas_y = self._world_to_canvas(world_x, world_y)
            canvas_points.extend([canvas_x, canvas_y])
        outline = (
            self.REGION_OUTLINE_SELECTED if is_selected else self.REGION_OUTLINE_DEFAULT
        )
        width = (
            self.REGION_WIDTH_SELECTED if is_selected else self.REGION_WIDTH_DEFAULT
        )
        polygon_id = self.create_polygon(
            *canvas_points,
            outline=outline,
            width=width,
            fill=self.REGION_FILL,
        )
        self._overlay_item_ids.append(polygon_id)

    def _draw_region(self, region: Any, is_selected: bool) -> None:
        try:
            x_min, y_min, x_max, y_max = (
                float(region.x_min),
                float(region.y_min),
                float(region.x_max),
                float(region.y_max),
            )
        except (AttributeError, TypeError, ValueError):
            return
        for coord in (x_min, y_min, x_max, y_max):
            if not math.isfinite(coord):
                return

        cx_min, cy_min = self._world_to_canvas(x_min, y_min)
        cx_max, cy_max = self._world_to_canvas(x_max, y_max)

        outline = (
            self.REGION_OUTLINE_SELECTED if is_selected else self.REGION_OUTLINE_DEFAULT
        )
        width = (
            self.REGION_WIDTH_SELECTED if is_selected else self.REGION_WIDTH_DEFAULT
        )
        rect_id = self.create_rectangle(
            cx_min,
            cy_min,
            cx_max,
            cy_max,
            outline=outline,
            width=width,
            fill=self.REGION_FILL,
        )
        self._overlay_item_ids.append(rect_id)

    def _draw_pose(self, pose: Any) -> None:
        try:
            x = float(pose.x)
            y = float(pose.y)
        except (AttributeError, TypeError, ValueError):
            return
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        yaw_obj = getattr(pose, 'yaw', None)
        yaw: Optional[float] = None
        try:
            if yaw_obj is not None:
                yaw_candidate = float(yaw_obj)
                if math.isfinite(yaw_candidate):
                    yaw = yaw_candidate
        except (TypeError, ValueError):
            yaw = None
        self._overlay_item_ids.extend(
            self._draw_pose_marker(
                x=x,
                y=y,
                yaw=yaw,
                outline=self.POSE_OUTLINE,
                fill=self.POSE_FILL,
                heading_color=self.POSE_HEADING,
                heading_length=self.POSE_HEADING_LENGTH,
            )
        )

    def _draw_pose_marker(
        self,
        *,
        x: float,
        y: float,
        yaw: Optional[float],
        outline: str,
        fill: str,
        heading_color: str,
        heading_length: int,
    ) -> List[int]:
        cx, cy = self._world_to_canvas(x, y)
        r = self.POSE_RADIUS
        item_ids: List[int] = []
        circle_id = self.create_oval(
            cx - r,
            cy - r,
            cx + r,
            cy + r,
            outline=outline,
            fill=fill,
        )
        item_ids.append(circle_id)
        if yaw is not None:
            heading_x = cx + math.cos(yaw) * float(heading_length)
            heading_y = cy - math.sin(yaw) * float(heading_length)
            heading_id = self.create_line(
                cx,
                cy,
                heading_x,
                heading_y,
                fill=heading_color,
                width=self.POSE_HEADING_WIDTH,
                arrow='last',
            )
            item_ids.append(heading_id)
        return item_ids

    def _world_to_canvas(self, world_x: float, world_y: float) -> Tuple[float, float]:
        u = (world_x - self._origin_x) / self._resolution
        v = self._img_h - (world_y - self._origin_y) / self._resolution
        cx = self._offset_x + u * self._scale
        cy = self._offset_y + v * self._scale
        return cx, cy


# ---------------------------------------------------------------------------
# Module exports
# ---------------------------------------------------------------------------


__all__ = [
    "AnnotationCanvas",
    "AnnotationCanvasError",
]
