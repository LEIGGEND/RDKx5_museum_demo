"""Region (rectangle) editor for the museum pointing selector GUI (Task 9).

The :class:`RegionTool` is the v1 region editor seam between the
canvas, the sidebar, and the staged annotation state. It owns three
concerns and nothing else:

* turning a canvas pixel drag into a world-frame rectangle for the
  exhibit currently selected in the sidebar,
* supporting click-to-select on existing regions and drag-to-move on
  a selected region,
* deleting the selected exhibit from the staged list when the
  operator presses ``<Delete>`` or ``<BackSpace>``.

All edits go through the staged :class:`AnnotationState` -- this
module never writes to disk.

v1 interaction model (per plan task 9)
--------------------------------------

* **Left-drag on empty canvas** creates (or replaces) a region for the
  exhibit currently selected in the sidebar. A drag of more than
  :data:`DRAG_THRESHOLD_PX` canvas pixels is required; below the
  threshold the press is treated as a click and no region is staged.
  No region is created when the sidebar reports no selection.
* **Click on an existing region** selects the matching exhibit. The
  selection is reflected through
  :attr:`AnnotationState.selected_annotation_index` /
  :attr:`AnnotationState.selected_exhibit_id`, and the canvas is
  re-rendered so the selected region is drawn in the
  "selected" style.
* **Drag-to-move on a selected region** translates the region bounds
  by the drag delta. A live preview is rendered during the drag and
  the new bounds are committed on mouse-up via
  :meth:`AnnotationState.stage_update`.
* **Delete** removes the selected exhibit from the staged list. The
  schema requires either a ``pose`` or a ``region`` per entry, so in
  v1 "delete the region" is equivalent to "delete the exhibit" (the
  explicit Save bridge will reject a poseless / regionless entry
  anyway).

Boundary rules
--------------

* No file I/O. All edits go through the staged
  :class:`AnnotationState`. The validator-guarded write path lives in
  :mod:`museum_pointing_selector_gui.write_bridge` (Task 8) and is
  the only place where the on-disk file changes.
* No new schema shapes. The staged region dict is exactly
  ``{"x_min", "y_min", "x_max", "y_max"}`` -- matching the current
  ``region_schema`` in ``semantic_map.schema.yaml``.
* No new top-level dependencies. The tool uses ``tkinter``,
  :func:`copy.deepcopy`, and the existing
  :mod:`museum_pointing_selector_gui.map_loader` /
  :mod:`museum_pointing_selector.annotation_loader` modules.
* No rotation-handle drag. v1 is axis-aligned rectangles; yaw is
  owned by :class:`museum_pointing_selector_gui.pose_tool.PoseTool`.

Public surface
--------------

* :class:`RegionTool` -- the only public class.
* :class:`RegionToolError` -- raised for argument-shape problems on
  the constructor; consistent with the renderer / adapter error
  classes elsewhere in the GUI package.
"""

from __future__ import annotations

import copy
import math
import tkinter as tk
from typing import Any, Callable, Dict, List, Optional, Tuple

from museum_pointing_selector.annotation_loader import (
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
)

from .map_loader import MapMetadata, pixel_to_world
from .staged_state import AnnotationState
from .exhibit_geometry import (
    ExhibitBox,
    axis_aligned_box_from_bounds,
    exhibit_box_from_metadata,
    exhibit_box_to_metadata,
    exhibit_box_to_region,
    exhibit_position_to_metadata,
    point_in_exhibit_box,
    rotate_exhibit_box_towards,
    translate_exhibit_box,
)


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------


# Drag-vs-click threshold in canvas pixels. A motion shorter than this
# distance between <Button-1> and <ButtonRelease-1> is treated as a
# click, not as a drag; longer motion is a drag.
DRAG_THRESHOLD_PX: int = 3


# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------


class RegionToolError(ValueError):
    """Raised for argument-shape problems on the region tool API.

    Inherits from :class:`ValueError` so callers that prefer a broad
    ``except ValueError`` for the GUI layer keep working, matching
    :class:`museum_pointing_selector_gui.canvas_renderer.AnnotationCanvasError`.
    """


# ---------------------------------------------------------------------------
# RegionTool
# ---------------------------------------------------------------------------


class RegionTool:
    """v1 rectangle / region editor.

    Parameters
    ----------
    state:
        The GUI's staged
        :class:`~museum_pointing_selector_gui.staged_state.model.AnnotationState`.
        All create / update / delete operations the tool performs
        flow through this object; the tool never touches disk.
    canvas:
        The :class:`AnnotationCanvas` the operator clicks on. The
        tool reads :attr:`AnnotationCanvas.fit_transform`,
        :attr:`AnnotationCanvas.image_size`, and
        :attr:`AnnotationCanvas.map_metadata` to convert canvas
        pixels to world coordinates. World-frame transform is
        delegated to :func:`museum_pointing_selector_gui.map_loader.pixel_to_world`.
    sidebar:
        The :class:`museum_pointing_selector_gui.sidebar.Sidebar` the
        tool reads the active exhibit ID from via
        :meth:`Sidebar.get_selected_exhibit_id`.
    on_state_changed:
        Optional callable invoked after every successful stage
        operation (create / update / delete). The GUI shell wires
        this to its "redraw + refresh dirty flag" routine.

    Notes
    -----
    The constructor is intentionally side-effect free: it does not
    bind any canvas events. Callers opt in explicitly via
    :meth:`activate` and :meth:`deactivate`. This matches the
    pattern used by :class:`museum_pointing_selector_gui.pose_tool.PoseTool`
    so the two tools can share a single canvas.
    """

    # --- defaults applied when staging a brand-new exhibit entry -------

    DEFAULT_FRAME: str = "map"
    """Frame written into newly-staged exhibits.

    The frame is required by the validator (R3) and must be one of
    the entries in ``allowed_frames``. ``map`` is the only frame
    the annotator GUI supports in v1.
    """

    DEFAULT_LABEL_FALLBACK: str = ""
    """Label written into a brand-new exhibit entry when the sidebar
    does not expose a richer display name. The schema requires a
    non-empty ``label`` (R3) so the empty string is only a safe
    default when the caller has populated a real label elsewhere."""

    def __init__(
        self,
        state: AnnotationState,
        canvas: Any,
        sidebar: Any,
        on_state_changed: Optional[Callable[[], None]] = None,
    ) -> None:
        if not isinstance(state, AnnotationState):
            raise RegionToolError(
                "RegionTool: state must be an AnnotationState, got "
                f"{type(state).__name__}"
            )
        if canvas is None:
            raise RegionToolError("RegionTool: canvas is required")
        if sidebar is None:
            raise RegionToolError("RegionTool: sidebar is required")
        if on_state_changed is not None and not callable(on_state_changed):
            raise RegionToolError(
                "RegionTool: on_state_changed must be callable or None, "
                f"got {type(on_state_changed).__name__}"
            )

        self._state = state
        self._canvas = canvas
        self._sidebar = sidebar
        self._on_state_changed = on_state_changed

        # --- drag state ------------------------------------------------
        # ``_drag_start`` is set on <Button-1> and cleared on
        # <ButtonRelease-1>. ``_drag_origin_region`` is the world
        # bounds of the region at drag start (only meaningful when
        # the press landed on an existing region). ``_in_move_mode``
        # flips True once the operator drags a selected region far
        # enough to count as a move.
        self._drag_start: Optional[Tuple[float, float]] = None
        self._drag_origin_region: Optional[
            Tuple[float, float, float, float]
        ] = None
        self._in_move_mode: bool = False

        # --- Tk binding handles (set by ``activate``) -----------------
        self._binding_button_down: Optional[str] = None
        self._binding_motion: Optional[str] = None
        self._binding_hover_motion: Optional[str] = None
        self._binding_button_up: Optional[str] = None
        self._binding_delete: Optional[str] = None
        self._binding_backspace: Optional[str] = None
        self._binding_escape: Optional[str] = None
        self._binding_combobox: Optional[str] = None
        self._pending_rotation_box: Optional[ExhibitBox] = None

        # Mirror the sidebar's combobox selection into the state's
        # ``selected_exhibit_id`` so downstream tools (PoseTool, the
        # save bridge) see the same value the operator sees. The
        # binding is installed up-front so the first exhibit pick is
        # captured even when the tool is later activated.
        self._install_combobox_binding()

    # ------------------------------------------------------------------
    # Public API: unit-testable handle_* methods
    # ------------------------------------------------------------------

    def handle_button_down(self, x: float, y: float) -> None:
        """Process a left-button press at canvas pixel ``(x, y)``.

        A press on an existing region selects that exhibit (updates
        :attr:`AnnotationState.selected_annotation_index` /
        :attr:`AnnotationState.selected_exhibit_id`) and arms
        move mode. A press on empty canvas arms create mode. The
        actual mutation happens on :meth:`handle_button_up`.
        """
        self._process_button_down(float(x), float(y))

    def handle_drag(self, x: float, y: float) -> None:
        """Process a B1-Motion event at canvas pixel ``(x, y)``.

        If the operator is moving a selected region and has moved
        past :data:`DRAG_THRESHOLD_PX` since the button press, the
        live preview is updated by re-rendering the canvas with the
        in-progress region bounds.
        """
        self._process_drag(float(x), float(y))

    def handle_button_up(self, x: float, y: float) -> None:
        """Process a left-button release at canvas pixel ``(x, y)``.

        Commits the gesture:

        * a drag on empty canvas stages a new region for the
          exhibit currently selected in the sidebar,
        * a drag on a selected region stages a move (replaces the
          exhibit's region in the staged list),
        * a click on empty canvas is a no-op,
        * a click on a region without a drag re-confirms the
          selection that was set on :meth:`handle_button_down`.
        """
        self._process_button_up(float(x), float(y))

    def handle_delete(self) -> bool:
        """Stage a delete of the currently selected exhibit.

        The "selected exhibit" is tracked in
        :attr:`AnnotationState.selected_exhibit_id` -- it is set by
        the sidebar combobox, by a click on an existing region, or
        by a successful create / move. v1 maps "delete the region"
        to "delete the exhibit": the schema requires either a
        ``pose`` or a ``region`` per entry, so stripping just the
        ``region`` key would leave the exhibit in a state the
        validator rejects on save. Deleting the whole entry keeps
        the failure modes simple and matches the plan's MUST DO
        ("On delete: state.stage_delete() for the selected
        exhibit").

        Returns ``True`` on success, ``False`` when no exhibit was
        selected or the selection was not present in the staged
        list (the no-op cases).
        """
        exhibit_id = self._state.selected_exhibit_id
        if not exhibit_id:
            return False
        try:
            self._state.stage_delete(exhibit_id)
        except KeyError:
            return False
        except ValueError:
            return False
        self._notify_change()
        return True

    def get_selected_index(self) -> Optional[int]:
        """Return the staged index of the selected exhibit, or ``None``.

        Reads :attr:`AnnotationState.selected_annotation_index`
        directly. ``None`` when nothing is selected, when the
        sidebar returns an empty / unknown id, or when the
        selection has not yet been staged. The returned index is a
        position in :attr:`AnnotationState.staged_exhibits`, ready
        for the canvas's ``selected_index`` argument.
        """
        idx = self._state.selected_annotation_index
        if idx is None:
            return None
        if not isinstance(idx, int):
            return None
        if idx < 0 or idx >= len(self._state.staged_exhibits):
            return None
        return idx

    # ------------------------------------------------------------------
    # Activation: Tk event binding
    # ------------------------------------------------------------------

    def activate(self) -> None:
        """Bind the canvas mouse + keyboard events to the tool.

        Idempotent: a second call is a no-op until :meth:`deactivate`
        runs. The bindings use ``add="+"`` so other handlers (e.g.
        the pose tool) can coexist on the same canvas.
        """
        if self._binding_button_down is not None:
            return
        bind = getattr(self._canvas, "bind", None)
        if bind is None:
            return
        try:
            self._binding_button_down = bind(
                "<Button-1>", self._on_canvas_button_down, add="+"
            )
            self._binding_motion = bind(
                "<B1-Motion>", self._on_canvas_drag, add="+"
            )
            self._binding_hover_motion = bind(
                "<Motion>", self._on_canvas_motion, add="+"
            )
            self._binding_button_up = bind(
                "<ButtonRelease-1>", self._on_canvas_button_up, add="+"
            )
            self._binding_delete = bind(
                "<Delete>", self._on_canvas_delete, add="+"
            )
            self._binding_backspace = bind(
                "<BackSpace>", self._on_canvas_delete, add="+"
            )
            self._binding_escape = bind(
                "<Escape>", self._on_canvas_escape, add="+"
            )
        except tk.TclError:
            # Tk refused the binding (e.g. canvas destroyed): roll
            # back any partial install and let the caller decide.
            self.deactivate()
            return
        # Keyboard events are routed to whichever widget has focus.
        # Focusing the canvas makes ``<Delete>`` / ``<BackSpace>``
        # reach the tool when the canvas is the active widget.
        focus_set = getattr(self._canvas, "focus_set", None)
        if focus_set is not None:
            try:
                focus_set()
            except tk.TclError:
                pass

    def deactivate(self) -> None:
        """Undo the bindings installed by :meth:`activate`. Idempotent."""
        unbind = getattr(self._canvas, "unbind", None)
        for binding in (
            self._binding_button_down,
            self._binding_motion,
            self._binding_hover_motion,
            self._binding_button_up,
            self._binding_delete,
            self._binding_backspace,
            self._binding_escape,
        ):
            if binding is None:
                continue
            if unbind is not None:
                try:
                    unbind(binding)
                except tk.TclError:
                    pass
        self._binding_button_down = None
        self._binding_motion = None
        self._binding_hover_motion = None
        self._binding_button_up = None
        self._binding_delete = None
        self._binding_backspace = None
        self._binding_escape = None
        self._cancel_interaction()

    # ------------------------------------------------------------------
    # Internal Tk event adapters
    # ------------------------------------------------------------------

    def _on_canvas_button_down(self, event: tk.Event) -> None:
        self._process_button_down(float(event.x), float(event.y))

    def _on_canvas_drag(self, event: tk.Event) -> None:
        self._process_drag(float(event.x), float(event.y))

    def _on_canvas_motion(self, event: tk.Event) -> None:
        self._process_motion(float(event.x), float(event.y))

    def _on_canvas_button_up(self, event: tk.Event) -> None:
        self._process_button_up(float(event.x), float(event.y))

    def _on_canvas_delete(self, _event: tk.Event) -> None:
        self.handle_delete()

    def _on_canvas_escape(self, _event: tk.Event) -> None:
        self._cancel_interaction()

    def _on_exhibit_changed(self, _event: Optional[tk.Event] = None) -> None:
        self._sync_selected_exhibit_from_sidebar()
        self._cancel_interaction(notify=False)
        self._notify_change()

    # ------------------------------------------------------------------
    # Internal: state machine
    # ------------------------------------------------------------------

    def _process_button_down(self, x: float, y: float) -> None:
        focus_set = getattr(self._canvas, "focus_set", None)
        if focus_set is not None:
            try:
                focus_set()
            except tk.TclError:
                pass
        if self._pending_rotation_box is not None:
            self._commit_pending_rotation(x, y)
            return
        self._drag_start = (float(x), float(y))
        self._drag_origin_region = None
        self._in_move_mode = False

        world = self._canvas_to_world(float(x), float(y))
        if world is None:
            # Click landed off the rendered map; clear the prior
            # selection and let the drag be a no-op.
            self._state.selected_annotation_index = None
            self._state.selected_exhibit_id = None
            self._notify_change()
            return

        wx, wy = world
        idx = self._find_region_at(wx, wy)
        if idx is not None:
            entry = self._state.staged_exhibits[idx]
            region = entry.get("region") if isinstance(entry, dict) else None
            if isinstance(region, dict):
                try:
                    self._drag_origin_region = (
                        float(region.get("x_min", 0.0)),
                        float(region.get("y_min", 0.0)),
                        float(region.get("x_max", 0.0)),
                        float(region.get("y_max", 0.0)),
                    )
                except (TypeError, ValueError):
                    self._drag_origin_region = None
            exhibit_id = entry.get("id") if isinstance(entry, dict) else None
            self._state.selected_annotation_index = idx
            self._state.selected_exhibit_id = (
                exhibit_id if isinstance(exhibit_id, str) else None
            )
        else:
            self._drag_origin_region = None
            self._state.selected_annotation_index = None
            self._state.selected_exhibit_id = None
        self._notify_change()

    def _process_drag(self, x: float, y: float) -> None:
        if self._pending_rotation_box is not None:
            return
        if self._drag_start is None:
            return
        sx, sy = self._drag_start
        dx = float(x) - sx
        dy = float(y) - sy
        if (
            not self._in_move_mode
            and self._drag_origin_region is not None
            and (abs(dx) > DRAG_THRESHOLD_PX or abs(dy) > DRAG_THRESHOLD_PX)
        ):
            self._in_move_mode = True

        if self._in_move_mode and self._drag_origin_region is not None:
            self._render_move_preview(dx, dy)
            return
        if self._drag_origin_region is None and (
            abs(dx) > DRAG_THRESHOLD_PX or abs(dy) > DRAG_THRESHOLD_PX
        ):
            self._render_create_preview(sx, sy, float(x), float(y))

    def _process_motion(self, x: float, y: float) -> None:
        if self._pending_rotation_box is None:
            return
        self._render_rotation_preview(float(x), float(y))

    def _process_button_up(self, x: float, y: float) -> None:
        if self._drag_start is None:
            return
        sx, sy = self._drag_start
        ex, ey = float(x), float(y)
        dx = ex - sx
        dy = ey - sy
        moved = abs(dx) > DRAG_THRESHOLD_PX or abs(dy) > DRAG_THRESHOLD_PX
        try:
            if self._in_move_mode and self._drag_origin_region is not None:
                self._commit_move(dx, dy)
            elif moved and self._drag_origin_region is None:
                self._commit_create(sx, sy, ex, ey)
            # else: click on empty canvas (no drag) or click on
            # existing region without drag -- the selection was
            # already updated in ``_process_button_down``; nothing
            # to commit.
        finally:
            self._drag_start = None
            self._drag_origin_region = None
            self._in_move_mode = False

    # ------------------------------------------------------------------
    # Internal: world coord helpers
    # ------------------------------------------------------------------

    def _canvas_to_world(
        self, cx: float, cy: float
    ) -> Optional[Tuple[float, float]]:
        """Convert canvas pixel ``(cx, cy)`` to world frame ``(wx, wy)``.

        The forward transform (private to the canvas) is::

            u = (world_x - origin_x) / resolution
            v = img_h - (world_y - origin_y) / resolution
            cx = offset_x + u * scale
            cy = offset_y + v * scale

        so the inverse is::

            u = (cx - offset_x) / scale
            v = (cy - offset_y) / scale
            px_x = u
            px_y = img_h - v
            world = pixel_to_world(px_x, px_y, metadata)

        The world-frame step is delegated to
        :func:`museum_pointing_selector_gui.map_loader.pixel_to_world`
        so the math is not re-implemented in this module. The
        canvas-to-pixel step reads the public, read-only
        ``fit_transform`` / ``image_size`` / ``map_metadata`` accessors
        of the canvas.

        Returns ``None`` when any required canvas state is missing
        (no map rendered yet, zero scale, missing metadata) or when
        the resulting world coordinates are non-finite.
        """
        try:
            scale, offset_x, offset_y = self._canvas.fit_transform
        except (AttributeError, ValueError, TypeError):
            return None
        try:
            scale = float(scale)
            offset_x = float(offset_x)
            offset_y = float(offset_y)
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(scale) and scale > 0.0):
            return None
        if not (math.isfinite(offset_x) and math.isfinite(offset_y)):
            return None

        try:
            img_w, img_h = self._canvas.image_size
        except (AttributeError, ValueError, TypeError):
            return None
        try:
            img_w = int(img_w)
            img_h = int(img_h)
        except (TypeError, ValueError):
            return None
        if img_w <= 0 or img_h <= 0:
            return None

        metadata = getattr(self._canvas, "map_metadata", None)
        if metadata is None:
            return None
        loader_metadata = self._to_loader_metadata(metadata)
        if loader_metadata is None:
            return None

        u = (cx - offset_x) / scale
        v = (cy - offset_y) / scale
        px_x = float(u)
        px_y = float(img_h) - float(v)
        try:
            world_x, world_y = pixel_to_world(
                px_x, px_y, loader_metadata
            )
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(world_x) and math.isfinite(world_y)):
            return None
        return (float(world_x), float(world_y))

    def _to_loader_metadata(self, metadata: Any) -> Optional[MapMetadata]:
        """Build a :class:`map_loader.MapMetadata` from whatever the
        canvas has.

        The canvas accepts any object exposing ``resolution`` and
        ``origin``; the production GUI passes
        :class:`museum_pointing_selector_gui.data_adapters.map_adapter.MapMetadata`
        while the loader test path passes the
        :class:`museum_pointing_selector_gui.map_loader.MapMetadata`.
        Both carry the same physical data; we adapt in-place.
        """
        if isinstance(metadata, MapMetadata):
            return metadata
        origin = getattr(metadata, "origin", None)
        resolution = getattr(metadata, "resolution", None)
        if origin is None or resolution is None:
            return None
        try:
            resolution_f = float(resolution)
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(resolution_f) and resolution_f > 0.0):
            return None
        try:
            origin_x = float(origin[0])
            origin_y = float(origin[1])
        except (TypeError, ValueError, IndexError):
            return None
        if not (math.isfinite(origin_x) and math.isfinite(origin_y)):
            return None
        try:
            origin_theta = float(origin[2]) if len(origin) >= 3 else 0.0
        except (TypeError, ValueError, IndexError):
            return None
        image = getattr(metadata, "image", None) or getattr(
            metadata, "image_path", ""
        )
        return MapMetadata(
            image=str(image) if image is not None else "",
            resolution=resolution_f,
            origin=(origin_x, origin_y, origin_theta),
        )

    def _find_region_at(self, wx: float, wy: float) -> Optional[int]:
        """Return the index of the staged exhibit whose region contains
        ``(wx, wy)``, or ``None``.

        Iterates in reverse so the topmost (most recently staged)
        region wins on overlap, mirroring the painter's algorithm
        used by the canvas renderer. Exhibits without a region are
        skipped.
        """
        for idx in range(len(self._state.staged_exhibits) - 1, -1, -1):
            entry = self._state.staged_exhibits[idx]
            if not isinstance(entry, dict):
                continue
            region = entry.get("region")
            metadata = entry.get("metadata") if isinstance(entry, dict) else None
            box = exhibit_box_from_metadata(metadata)
            if box is not None and point_in_exhibit_box(box, wx, wy):
                return idx
            if not isinstance(region, dict):
                continue
            try:
                x_min = float(region.get("x_min", 0.0))
                y_min = float(region.get("y_min", 0.0))
                x_max = float(region.get("x_max", 0.0))
                y_max = float(region.get("y_max", 0.0))
            except (TypeError, ValueError):
                continue
            if not (
                math.isfinite(x_min)
                and math.isfinite(y_min)
                and math.isfinite(x_max)
                and math.isfinite(y_max)
            ):
                continue
            if x_min <= wx <= x_max and y_min <= wy <= y_max:
                return idx
        return None

    # ------------------------------------------------------------------
    # Internal: mutations
    # ------------------------------------------------------------------

    def _commit_create(
        self, sx: float, sy: float, ex: float, ey: float
    ) -> None:
        # Convert both endpoints to world frame. Bails when the
        # canvas has not been loaded.
        w1 = self._canvas_to_world(sx, sy)
        if w1 is None:
            return
        w2 = self._canvas_to_world(ex, ey)
        if w2 is None:
            return
        wx1, wy1 = w1
        wx2, wy2 = w2
        x_min = min(wx1, wx2)
        x_max = max(wx1, wx2)
        y_min = min(wy1, wy2)
        y_max = max(wy1, wy2)
        box = axis_aligned_box_from_bounds(x_min, y_min, x_max, y_max)
        if box is None:
            return
        idx = self._stage_box_for_selected_exhibit(box)
        if idx is None:
            return
        self._begin_pending_rotation(box)

    def _commit_move(self, dx_canvas: float, dy_canvas: float) -> None:
        if self._drag_origin_region is None:
            return
        if self._drag_start is None:
            return
        sx, sy = self._drag_start
        # Convert the canvas-pixel delta to a world delta by
        # sampling the inverse canvas transform at the start and
        # the current position. The two world points share the
        # same canvas y-flip and resolution, so the difference is
        # a constant that the renderer's scale cancels out.
        w_start = self._canvas_to_world(sx, sy)
        w_end = self._canvas_to_world(sx + dx_canvas, sy + dy_canvas)
        if w_start is None or w_end is None:
            return
        dwx = w_end[0] - w_start[0]
        dwy = w_end[1] - w_start[1]
        idx = self._state.selected_annotation_index
        if idx is None or idx < 0 or idx >= len(self._state.staged_exhibits):
            return
        entry = self._state.staged_exhibits[idx]
        if not isinstance(entry, dict):
            return
        box = exhibit_box_from_metadata(entry.get("metadata"))
        if box is not None:
            moved_box = translate_exhibit_box(box, dwx, dwy)
            if moved_box is None:
                return
            self._stage_box_for_index(idx, moved_box)
            return
        x_min, y_min, x_max, y_max = self._drag_origin_region
        self._stage_region_for_index(
            idx,
            x_min=x_min + dwx,
            y_min=y_min + dwy,
            x_max=x_max + dwx,
            y_max=y_max + dwy,
        )

    def _stage_box_for_selected_exhibit(self, box: ExhibitBox) -> Optional[int]:
        exhibit_id = self._state.selected_exhibit_id or self._get_selected_exhibit_id()
        if not exhibit_id:
            return None
        existing_idx = self._find_staged_index(exhibit_id)
        region = exhibit_box_to_region(box)
        metadata_update = {
            "exhibit_box": exhibit_box_to_metadata(box),
            "exhibit_position": exhibit_position_to_metadata(box),
        }
        if existing_idx is not None:
            entry = copy.deepcopy(self._state.staged_exhibits[existing_idx])
            entry["region"] = region
            metadata = dict(entry.get("metadata") or {})
            metadata.update(metadata_update)
            entry["metadata"] = metadata
            try:
                self._state.stage_update(exhibit_id, entry)
            except (KeyError, ValueError):
                return None
        else:
            new_entry: Dict[str, Any] = {
                "id": exhibit_id,
                "frame": self.DEFAULT_FRAME,
                "label": exhibit_id or self.DEFAULT_LABEL_FALLBACK,
                "region": region,
                "metadata": metadata_update,
            }
            try:
                self._state.stage_create(new_entry)
            except ValueError:
                return None
        new_index = self._find_staged_index(exhibit_id)
        self._state.selected_annotation_index = new_index
        self._state.selected_exhibit_id = exhibit_id
        self._notify_change()
        return new_index

    def _stage_box_for_index(self, idx: Optional[int], box: ExhibitBox) -> Optional[int]:
        if idx is None or idx < 0 or idx >= len(self._state.staged_exhibits):
            return None
        entry = self._state.staged_exhibits[idx]
        if not isinstance(entry, dict):
            return None
        exhibit_id = entry.get("id")
        if not isinstance(exhibit_id, str) or not exhibit_id:
            return None
        new_entry = copy.deepcopy(entry)
        new_entry["region"] = exhibit_box_to_region(box)
        metadata = dict(new_entry.get("metadata") or {})
        metadata["exhibit_box"] = exhibit_box_to_metadata(box)
        metadata["exhibit_position"] = exhibit_position_to_metadata(box)
        new_entry["metadata"] = metadata
        try:
            self._state.stage_update(exhibit_id, new_entry)
        except (KeyError, ValueError):
            return None
        new_index = self._find_staged_index(exhibit_id)
        self._state.selected_annotation_index = new_index
        self._state.selected_exhibit_id = exhibit_id
        self._notify_change()
        return new_index

    def _stage_region_for_selected_exhibit(
        self,
        x_min: float,
        y_min: float,
        x_max: float,
        y_max: float,
    ) -> Optional[int]:
        exhibit_id = self._state.selected_exhibit_id or self._get_selected_exhibit_id()
        if not exhibit_id:
            # MUST NOT allow creation when no exhibit is selected.
            return None

        region: Dict[str, float] = {
            "x_min": float(x_min),
            "y_min": float(y_min),
            "x_max": float(x_max),
            "y_max": float(y_max),
        }

        existing_idx = self._find_staged_index(exhibit_id)
        if existing_idx is not None:
            entry = copy.deepcopy(self._state.staged_exhibits[existing_idx])
            entry["region"] = region
            try:
                self._state.stage_update(exhibit_id, entry)
            except (KeyError, ValueError):
                return None
        else:
            new_entry: Dict[str, Any] = {
                "id": exhibit_id,
                "frame": self.DEFAULT_FRAME,
                "label": exhibit_id or self.DEFAULT_LABEL_FALLBACK,
                "region": region,
            }
            try:
                self._state.stage_create(new_entry)
            except ValueError:
                return None

        new_index = self._find_staged_index(exhibit_id)
        self._state.selected_annotation_index = new_index
        self._state.selected_exhibit_id = exhibit_id
        self._notify_change()
        return new_index

    def _stage_region_for_index(
        self,
        idx: Optional[int],
        x_min: float,
        y_min: float,
        x_max: float,
        y_max: float,
    ) -> Optional[int]:
        if idx is None:
            return None
        if idx < 0 or idx >= len(self._state.staged_exhibits):
            return None
        entry = self._state.staged_exhibits[idx]
        if not isinstance(entry, dict):
            return None
        exhibit_id = entry.get("id")
        if not isinstance(exhibit_id, str) or not exhibit_id:
            return None
        new_entry = copy.deepcopy(entry)
        new_entry["region"] = {
            "x_min": float(x_min),
            "y_min": float(y_min),
            "x_max": float(x_max),
            "y_max": float(y_max),
        }
        try:
            self._state.stage_update(exhibit_id, new_entry)
        except (KeyError, ValueError):
            return None
        new_index = self._find_staged_index(exhibit_id)
        self._state.selected_annotation_index = new_index
        self._state.selected_exhibit_id = exhibit_id
        self._notify_change()
        return new_index

    def _find_staged_index(self, exhibit_id: str) -> Optional[int]:
        for idx, entry in enumerate(self._state.staged_exhibits):
            if isinstance(entry, dict) and entry.get("id") == exhibit_id:
                return idx
        return None

    # ------------------------------------------------------------------
    # Internal: live preview
    # ------------------------------------------------------------------

    def _build_annotation(self, entry: Any) -> ExhibitAnnotation:
        """Convert a staged exhibit dict into a
        :class:`museum_pointing_selector.annotation_loader.ExhibitAnnotation`
        suitable for the canvas's :meth:`render_annotations`.

        The converter is defensive: missing or malformed ``region`` /
        ``pose`` dicts degrade to ``None`` instead of raising, so a
        partially-edited staged entry still renders.
        """
        region_obj: Optional[ExhibitRegion] = None
        pose_obj: Optional[ExhibitPose] = None
        if isinstance(entry, dict):
            region_dict = entry.get("region")
            if isinstance(region_dict, dict):
                try:
                    region_obj = ExhibitRegion(
                        x_min=float(region_dict.get("x_min", 0.0)),
                        y_min=float(region_dict.get("y_min", 0.0)),
                        x_max=float(region_dict.get("x_max", 0.0)),
                        y_max=float(region_dict.get("y_max", 0.0)),
                    )
                except (TypeError, ValueError):
                    region_obj = None
            pose_dict = entry.get("pose")
            if isinstance(pose_dict, dict):
                yaw_raw = pose_dict.get("yaw")
                yaw_obj: Optional[float] = None
                if (
                    isinstance(yaw_raw, (int, float))
                    and not isinstance(yaw_raw, bool)
                ):
                    try:
                        yaw_obj = float(yaw_raw)
                    except (TypeError, ValueError):
                        yaw_obj = None
                try:
                    pose_obj = ExhibitPose(
                        x=float(pose_dict.get("x", 0.0)),
                        y=float(pose_dict.get("y", 0.0)),
                        yaw=yaw_obj,
                    )
                except (TypeError, ValueError):
                    pose_obj = None
            return ExhibitAnnotation(
                id=str(entry.get("id", "")),
                frame=str(entry.get("frame", "map")),
                label=str(entry.get("label", "")),
                region=region_obj,
                pose=pose_obj,
                aliases=list(entry.get("aliases", []) or []),
                description=entry.get("description"),
                metadata=dict(entry.get("metadata", {}) or {}),
            )
        return ExhibitAnnotation(
            id="",
            frame="map",
            label="",
            region=None,
            pose=None,
        )

    def _build_annotations(self) -> List[ExhibitAnnotation]:
        return [
            self._build_annotation(entry)
            for entry in self._state.staged_exhibits
        ]

    def _render_move_preview(
        self, dx_canvas: float, dy_canvas: float
    ) -> None:
        if self._drag_origin_region is None:
            return
        if self._drag_start is None:
            return
        idx = self._state.selected_annotation_index
        if idx is None:
            return
        sx, sy = self._drag_start
        w_start = self._canvas_to_world(sx, sy)
        w_end = self._canvas_to_world(sx + dx_canvas, sy + dy_canvas)
        if w_start is None or w_end is None:
            return
        dwx = w_end[0] - w_start[0]
        dwy = w_end[1] - w_start[1]
        x_min, y_min, x_max, y_max = self._drag_origin_region
        annotations = self._build_annotations()
        if not (0 <= idx < len(annotations)):
            return
        entry = self._state.staged_exhibits[idx]
        box = exhibit_box_from_metadata(entry.get("metadata") if isinstance(entry, dict) else None)
        if box is not None:
            moved_box = translate_exhibit_box(box, dwx, dwy)
            if moved_box is None:
                return
            original = annotations[idx]
            metadata = dict(original.metadata or {})
            metadata["exhibit_box"] = exhibit_box_to_metadata(moved_box)
            metadata["exhibit_position"] = exhibit_position_to_metadata(moved_box)
            annotations[idx] = ExhibitAnnotation(
                id=original.id,
                frame=original.frame,
                label=original.label,
                region=original.region,
                pose=original.pose,
                aliases=list(original.aliases or []),
                description=original.description,
                metadata=metadata,
            )
            render = getattr(self._canvas, "render_annotations", None)
            if render is None:
                return
            try:
                render(annotations, self._state.selected_annotation_index)
            except (tk.TclError, ValueError):
                pass
            return
        preview_region = ExhibitRegion(
            x_min=x_min + dwx,
            y_min=y_min + dwy,
            x_max=x_max + dwx,
            y_max=y_max + dwy,
        )
        original = annotations[idx]
        annotations[idx] = ExhibitAnnotation(
            id=original.id,
            frame=original.frame,
            label=original.label,
            region=preview_region,
            pose=original.pose,
            aliases=list(original.aliases or []),
            description=original.description,
            metadata=dict(original.metadata or {}),
        )
        render = getattr(self._canvas, "render_annotations", None)
        if render is None:
            return
        try:
            render(annotations, self._state.selected_annotation_index)
        except (tk.TclError, ValueError):
            pass

    def _render_create_preview(self, sx: float, sy: float, ex: float, ey: float) -> None:
        exhibit_id = self._state.selected_exhibit_id or self._get_selected_exhibit_id()
        if not exhibit_id:
            return
        w1 = self._canvas_to_world(sx, sy)
        w2 = self._canvas_to_world(ex, ey)
        if w1 is None or w2 is None:
            return
        box = axis_aligned_box_from_bounds(
            min(w1[0], w2[0]),
            min(w1[1], w2[1]),
            max(w1[0], w2[0]),
            max(w1[1], w2[1]),
        )
        if box is None:
            return
        self._render_box_preview(exhibit_id, box)

    def _render_rotation_preview(self, x: float, y: float) -> None:
        if self._pending_rotation_box is None:
            return
        exhibit_id = self._state.selected_exhibit_id or self._get_selected_exhibit_id()
        if not exhibit_id:
            return
        world = self._canvas_to_world(x, y)
        if world is None:
            self._render_box_preview(exhibit_id, self._pending_rotation_box)
            return
        rotated_box = rotate_exhibit_box_towards(
            self._pending_rotation_box,
            world[0],
            world[1],
        )
        if rotated_box is None:
            return
        self._render_box_preview(exhibit_id, rotated_box)

    def _render_box_preview(self, exhibit_id: str, box: ExhibitBox) -> None:
        annotations = self._build_annotations()
        idx = self._find_staged_index(exhibit_id)
        preview_region_dict = exhibit_box_to_region(box)
        preview_region = ExhibitRegion(
            x_min=preview_region_dict["x_min"],
            y_min=preview_region_dict["y_min"],
            x_max=preview_region_dict["x_max"],
            y_max=preview_region_dict["y_max"],
        )
        if idx is not None and 0 <= idx < len(annotations):
            original = annotations[idx]
            metadata = dict(original.metadata or {})
            metadata["exhibit_box"] = exhibit_box_to_metadata(box)
            metadata["exhibit_position"] = exhibit_position_to_metadata(box)
            annotations[idx] = ExhibitAnnotation(
                id=original.id,
                frame=original.frame,
                label=original.label,
                region=preview_region,
                pose=original.pose,
                aliases=list(original.aliases or []),
                description=original.description,
                metadata=metadata,
            )
            selected_index = idx
        else:
            annotations.append(
                ExhibitAnnotation(
                    id=exhibit_id,
                    frame=self.DEFAULT_FRAME,
                    label=exhibit_id,
                    region=preview_region,
                    pose=None,
                    aliases=[],
                    description=None,
                    metadata={
                        "exhibit_box": exhibit_box_to_metadata(box),
                        "exhibit_position": exhibit_position_to_metadata(box),
                    },
                )
            )
            selected_index = len(annotations) - 1
        render = getattr(self._canvas, "render_annotations", None)
        if render is None:
            return
        try:
            render(annotations, selected_index)
        except (tk.TclError, ValueError):
            pass

    def _begin_pending_rotation(self, box: ExhibitBox) -> None:
        self._pending_rotation_box = box
        exhibit_id = self._state.selected_exhibit_id or self._get_selected_exhibit_id()
        if exhibit_id:
            self._render_box_preview(exhibit_id, box)

    def _commit_pending_rotation(self, x: float, y: float) -> None:
        if self._pending_rotation_box is None:
            return
        world = self._canvas_to_world(x, y)
        if world is None:
            return
        rotated_box = rotate_exhibit_box_towards(
            self._pending_rotation_box,
            world[0],
            world[1],
        )
        if rotated_box is None:
            return
        exhibit_id = self._state.selected_exhibit_id or self._get_selected_exhibit_id()
        if not exhibit_id:
            return
        idx = self._find_staged_index(exhibit_id)
        if idx is None:
            self._stage_box_for_selected_exhibit(rotated_box)
        else:
            self._stage_box_for_index(idx, rotated_box)
        self._pending_rotation_box = None

    def _cancel_interaction(self, *, notify: bool = True) -> None:
        self._drag_start = None
        self._drag_origin_region = None
        self._in_move_mode = False
        self._pending_rotation_box = None
        if notify:
            self._notify_change()

    # ------------------------------------------------------------------
    # Internal: sidebar / state sync
    # ------------------------------------------------------------------

    def _get_selected_exhibit_id(self) -> str:
        """Read the active exhibit ID from the sidebar; empty on any failure."""
        getter = getattr(self._sidebar, "get_selected_exhibit_id", None)
        if getter is None:
            return ""
        try:
            value = getter()
        except tk.TclError:
            return ""
        if not isinstance(value, str):
            return ""
        return value

    def _sync_selected_exhibit_from_sidebar(self) -> None:
        """Mirror the sidebar's selection into
        :attr:`AnnotationState.selected_exhibit_id`."""
        exhibit_id = self._get_selected_exhibit_id()
        if exhibit_id:
            self._state.selected_exhibit_id = exhibit_id
        # When the user changes the exhibit, the previous region
        # selection is no longer the focus; clear it so the
        # canvas's "selected" outline follows the new sidebar pick.
        if (
            self._state.selected_exhibit_id
            and self._state.selected_exhibit_id != exhibit_id
        ):
            self._state.selected_annotation_index = None

    def _install_combobox_binding(self) -> None:
        combobox = getattr(self._sidebar, "_exhibit_combobox", None)
        if combobox is None:
            return
        bind = getattr(combobox, "bind", None)
        if bind is None:
            return
        try:
            self._binding_combobox = bind(
                "<<ComboboxSelected>>",
                self._on_exhibit_changed,
                add="+",
            )
        except tk.TclError:
            self._binding_combobox = None

    def _notify_change(self) -> None:
        """Fire the on_state_changed callback, swallowing handler errors.

        The GUI shell typically wires this to "redraw the canvas and
        refresh the sidebar dirty indicator". A buggy handler
        should not break the staging path; logging is the GUI's
        responsibility.
        """
        if self._on_state_changed is None:
            return
        try:
            self._on_state_changed()
        except Exception:
            pass


__all__ = [
    "DRAG_THRESHOLD_PX",
    "RegionTool",
    "RegionToolError",
]
