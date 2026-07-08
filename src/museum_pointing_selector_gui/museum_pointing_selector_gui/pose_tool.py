from __future__ import annotations

import copy
import math
import tkinter as tk
from tkinter import ttk
from typing import Any, Callable, Dict, Optional, Tuple

from .staged_state import AnnotationState


class PoseToolError(ValueError):
    pass


class PoseTool:

    DEFAULT_FRAME: str = "map"
    YAW_ENTRY_WIDTH: int = 10
    STATUS_FG: str = "#555555"

    def __init__(
        self,
        state: AnnotationState,
        canvas: Any,
        sidebar: Any,
        on_state_changed: Optional[Callable[[], None]] = None,
    ) -> None:
        if not isinstance(state, AnnotationState):
            raise PoseToolError(
                "PoseTool: state must be an AnnotationState, got "
                f"{type(state).__name__}"
            )
        if canvas is None:
            raise PoseToolError("PoseTool: canvas is required")
        if sidebar is None:
            raise PoseToolError("PoseTool: sidebar is required")
        if on_state_changed is not None and not callable(on_state_changed):
            raise PoseToolError(
                "PoseTool: on_state_changed must be callable or None, got "
                f"{type(on_state_changed).__name__}"
            )

        self._state = state
        self._canvas = canvas
        self._sidebar = sidebar
        self._on_state_changed = on_state_changed

        self._yaw_var: Optional[tk.StringVar] = None
        self._status_var: Optional[tk.StringVar] = None
        self._editor_widget: Optional[tk.Widget] = None
        self._yaw_entry: Optional[ttk.Entry] = None
        self._apply_button: Optional[ttk.Button] = None
        self._delete_button: Optional[ttk.Button] = None

        self._canvas_click_binding: Optional[str] = None
        self._canvas_motion_binding: Optional[str] = None
        self._canvas_escape_binding: Optional[str] = None
        self._combobox_binding: Optional[str] = None

        self._pending_anchor_world: Optional[Tuple[float, float]] = None

        self._sync_selected_exhibit_from_sidebar()

    def handle_click(self, x: float, y: float) -> Optional[int]:
        focus_set = getattr(self._canvas, "focus_set", None)
        if focus_set is not None:
            try:
                focus_set()
            except tk.TclError:
                pass
        exhibit_id = self._get_selected_exhibit_id().strip()
        if not exhibit_id:
            self._cancel_pending_pose()
            self._set_status("Select an exhibit before clicking")
            return None

        world = self._canvas_to_world(float(x), float(y))
        if world is None:
            self._set_status("Click outside the rendered map area")
            return None
        world_x, world_y = world

        self._sync_selected_exhibit_from_sidebar()
        if self._state.selected_exhibit_id != exhibit_id:
            self._state.selected_exhibit_id = exhibit_id
            self._state.selected_annotation_index = self.get_selected_index()

        if self._pending_anchor_world is None:
            self._pending_anchor_world = (world_x, world_y)
            self._render_preview(world_x, world_y, None)
            self._notify_change()
            self._set_status(
                f"Anchor set at ({world_x:.3f}, {world_y:.3f}); click again to set yaw"
            )
            return self.get_selected_index()

        anchor_world_x, anchor_world_y = self._pending_anchor_world
        distance = math.hypot(world_x - anchor_world_x, world_y - anchor_world_y)
        if distance <= 1e-6:
            self._render_preview(anchor_world_x, anchor_world_y, None)
            self._set_status("Second click too close to anchor; move cursor to define yaw")
            return None

        yaw = math.atan2(world_y - anchor_world_y, world_x - anchor_world_x)
        pose = self._build_pose_dict(anchor_world_x, anchor_world_y, yaw)

        try:
            self._stage_pose(exhibit_id, pose)
        except ValueError as exc:
            self._cancel_pending_pose()
            self._set_status(f"Stage failed: {exc}")
            return None

        self.set_yaw(yaw)
        self._cancel_pending_pose()
        idx = self.get_selected_index()
        self._set_status(
            f"Placed pose ({anchor_world_x:.3f}, {anchor_world_y:.3f}) yaw={yaw:g}"
        )
        return idx

    def handle_motion(self, x: float, y: float) -> None:
        if self._pending_anchor_world is None:
            return
        anchor_world_x, anchor_world_y = self._pending_anchor_world
        world = self._canvas_to_world(float(x), float(y))
        if world is None:
            self._render_preview(anchor_world_x, anchor_world_y, None)
            return
        world_x, world_y = world
        yaw: Optional[float] = None
        if math.hypot(world_x - anchor_world_x, world_y - anchor_world_y) > 1e-6:
            yaw = math.atan2(world_y - anchor_world_y, world_x - anchor_world_x)
        self._render_preview(anchor_world_x, anchor_world_y, yaw)

    def handle_delete(self) -> bool:
        exhibit_id = self._get_selected_exhibit_id().strip()
        if not exhibit_id:
            self._set_status("Select an exhibit before deleting")
            return False
        try:
            self._state.stage_delete(exhibit_id)
        except KeyError:
            self._set_status(f"Exhibit not staged: {exhibit_id}")
            return False
        except ValueError as exc:
            self._set_status(f"Delete failed: {exc}")
            return False
        self._cancel_pending_pose()
        self._notify_change()
        self._set_status(f"Deleted exhibit: {exhibit_id}")
        return True

    def get_selected_index(self) -> Optional[int]:
        exhibit_id = self._get_selected_exhibit_id().strip()
        if not exhibit_id:
            return None
        for idx, entry in enumerate(self._state.staged_exhibits):
            if entry.get("id") == exhibit_id:
                return idx
        return None

    def get_pose_editor_widget(
        self, parent: Optional[tk.Misc] = None
    ) -> tk.Widget:
        if self._editor_widget is not None:
            return self._editor_widget
        if parent is None:
            parent = self._sidebar

        frame = ttk.LabelFrame(parent, text="Pose editor")
        self._yaw_var = tk.StringVar(value="")
        self._status_var = tk.StringVar(value="")

        yaw_label = ttk.Label(frame, text="Yaw (rad)")
        yaw_label.grid(row=0, column=0, sticky="w", padx=6, pady=4)

        self._yaw_entry = ttk.Entry(
            frame,
            textvariable=self._yaw_var,
            width=self.YAW_ENTRY_WIDTH,
        )
        self._yaw_entry.grid(row=0, column=1, sticky="ew", padx=6, pady=4)

        self._apply_button = ttk.Button(frame, text="Apply", command=self._on_apply)
        self._apply_button.grid(row=1, column=0, sticky="ew", padx=6, pady=4)

        self._delete_button = ttk.Button(frame, text="Delete", command=self.handle_delete)
        self._delete_button.grid(row=1, column=1, sticky="ew", padx=6, pady=4)

        status_label = ttk.Label(
            frame, textvariable=self._status_var, foreground=self.STATUS_FG
        )
        status_label.grid(row=2, column=0, columnspan=2, sticky="w", padx=6, pady=(0, 4))

        frame.columnconfigure(1, weight=1)
        self._editor_widget = frame
        self.set_yaw(self._current_pose_yaw())
        return frame

    def set_yaw(self, value: Optional[float]) -> None:
        if self._yaw_var is None:
            return
        if value is None:
            self._yaw_var.set("")
            return
        try:
            v = float(value)
        except (TypeError, ValueError):
            self._yaw_var.set("")
            return
        if not math.isfinite(v):
            self._yaw_var.set("")
            return
        self._yaw_var.set(f"{v:g}")

    def get_yaw(self) -> Optional[float]:
        return self._read_yaw_from_widget()

    def activate(self) -> None:
        if self._canvas_click_binding is not None:
            return
        bind = getattr(self._canvas, "bind", None)
        if bind is None:
            return
        try:
            self._canvas_click_binding = bind("<Button-1>", self._on_canvas_click, add="+")
            self._canvas_motion_binding = bind("<Motion>", self._on_canvas_motion, add="+")
            self._canvas_escape_binding = bind("<Escape>", self._on_canvas_escape, add="+")
        except tk.TclError:
            self._canvas_click_binding = None
            self._canvas_motion_binding = None
            self._canvas_escape_binding = None
        self._install_combobox_binding()

    def deactivate(self) -> None:
        unbind = getattr(self._canvas, "unbind", None)
        if unbind is not None:
            for sequence, binding in (
                ("<Button-1>", self._canvas_click_binding),
                ("<Motion>", self._canvas_motion_binding),
                ("<Escape>", self._canvas_escape_binding),
            ):
                if binding is None:
                    continue
                try:
                    unbind(sequence, binding)
                except tk.TclError:
                    pass
        self._canvas_click_binding = None
        self._canvas_motion_binding = None
        self._canvas_escape_binding = None
        self._remove_combobox_binding()
        self._cancel_pending_pose()

    def _on_canvas_click(self, event: tk.Event) -> None:
        focus_set = getattr(self._canvas, "focus_set", None)
        if focus_set is not None:
            try:
                focus_set()
            except tk.TclError:
                pass
        self.handle_click(event.x, event.y)

    def _on_canvas_motion(self, event: tk.Event) -> None:
        self.handle_motion(event.x, event.y)

    def _on_canvas_escape(self, _event: tk.Event) -> None:
        if self._pending_anchor_world is None:
            return
        self._cancel_pending_pose()
        self._set_status("Pose placement canceled")

    def _on_exhibit_changed(self, _event: Optional[tk.Event] = None) -> None:
        self._sync_selected_exhibit_from_sidebar()
        self._cancel_pending_pose()
        self.set_yaw(self._current_pose_yaw())
        self._notify_change()

    def _on_apply(self) -> None:
        exhibit_id = self._get_selected_exhibit_id().strip()
        if not exhibit_id:
            self._set_status("Select an exhibit before applying")
            return

        idx = self.get_selected_index()
        if idx is None:
            self._set_status(f"No staged pose for {exhibit_id}; click canvas first")
            return

        entry = copy.deepcopy(self._state.staged_exhibits[idx])
        pose = entry.get("pose")
        if not isinstance(pose, dict) or "x" not in pose or "y" not in pose:
            self._set_status("No staged pose; click canvas to place one")
            return

        yaw = self._read_yaw_from_widget()
        new_pose: Dict[str, Any] = {"x": pose["x"], "y": pose["y"]}
        if yaw is not None:
            new_pose["yaw"] = yaw
        entry["pose"] = new_pose

        try:
            self._state.stage_update(exhibit_id, entry)
        except (KeyError, ValueError) as exc:
            self._set_status(f"Apply failed: {exc}")
            return

        self._state.selected_exhibit_id = exhibit_id
        self._state.selected_annotation_index = idx
        self._cancel_pending_pose()
        self._notify_change()
        if yaw is None:
            self._set_status("Yaw cleared")
        else:
            self._set_status(f"Yaw set to {yaw:g}")

    def _get_selected_exhibit_id(self) -> str:
        getter = getattr(self._sidebar, "get_selected_exhibit_id", None)
        if getter is None:
            return ""
        try:
            value = getter()
        except tk.TclError:
            return ""
        return value if isinstance(value, str) else ""

    def _sync_selected_exhibit_from_sidebar(self) -> None:
        exhibit_id = self._get_selected_exhibit_id().strip()
        self._state.selected_exhibit_id = exhibit_id or None
        self._state.selected_annotation_index = self.get_selected_index()

    def _current_pose_yaw(self) -> Optional[float]:
        exhibit_id = self._get_selected_exhibit_id().strip()
        if not exhibit_id:
            return None
        for entry in self._state.staged_exhibits:
            if entry.get("id") != exhibit_id:
                continue
            pose = entry.get("pose")
            if not isinstance(pose, dict):
                return None
            yaw = pose.get("yaw")
            try:
                yaw_value = float(yaw)
            except (TypeError, ValueError):
                return None
            return yaw_value if math.isfinite(yaw_value) else None
        return None

    def _canvas_to_world(self, cx: float, cy: float) -> Optional[Tuple[float, float]]:
        converter = getattr(self._canvas, "canvas_to_world", None)
        if callable(converter):
            try:
                world = converter(cx, cy)
            except (tk.TclError, ValueError, TypeError):
                world = None
            if world is not None:
                return world

        try:
            scale, offset_x, offset_y = self._canvas.fit_transform
            img_w, img_h = self._canvas.image_size
            metadata = self._canvas.map_metadata
            origin = getattr(metadata, "origin", None)
            resolution = getattr(metadata, "resolution", None)
            origin_x = float(origin[0])
            origin_y = float(origin[1])
            res = float(resolution)
        except (AttributeError, ValueError, TypeError, IndexError):
            return None
        if not math.isfinite(scale) or scale <= 0.0 or img_w <= 0 or img_h <= 0:
            return None
        u = (cx - float(offset_x)) / float(scale)
        v = (cy - float(offset_y)) / float(scale)
        world_x = u * res + origin_x
        world_y = (int(img_h) - v) * res + origin_y
        if not (math.isfinite(world_x) and math.isfinite(world_y)):
            return None
        return (world_x, world_y)

    def _read_yaw_from_widget(self) -> Optional[float]:
        if self._yaw_var is None:
            return None
        try:
            raw = self._yaw_var.get()
        except tk.TclError:
            return None
        if not isinstance(raw, str):
            return None
        raw = raw.strip()
        if not raw:
            return None
        try:
            value = float(raw)
        except (TypeError, ValueError):
            return None
        return value if math.isfinite(value) else None

    def _build_pose_dict(self, x: float, y: float, yaw: Optional[float]) -> Dict[str, Any]:
        pose: Dict[str, Any] = {"x": float(x), "y": float(y)}
        if yaw is not None:
            pose["yaw"] = float(yaw)
        return pose

    def _stage_pose(self, exhibit_id: str, pose: Dict[str, Any]) -> None:
        idx: Optional[int] = None
        for i, entry in enumerate(self._state.staged_exhibits):
            if entry.get("id") == exhibit_id:
                idx = i
                break
        if idx is None:
            new_entry: Dict[str, Any] = {
                "id": exhibit_id,
                "frame": self.DEFAULT_FRAME,
                "label": exhibit_id,
                "pose": pose,
            }
            self._state.stage_create(new_entry)
            self._state.selected_annotation_index = len(self._state.staged_exhibits) - 1
        else:
            entry = copy.deepcopy(self._state.staged_exhibits[idx])
            entry["pose"] = pose
            self._state.stage_update(exhibit_id, entry)
            self._state.selected_annotation_index = idx
        self._state.selected_exhibit_id = exhibit_id
        self._notify_change()

    def _render_preview(
        self,
        world_x: Optional[float],
        world_y: Optional[float],
        yaw: Optional[float],
    ) -> None:
        renderer = getattr(self._canvas, "set_pose_preview", None)
        if renderer is None:
            return
        try:
            renderer(world_x, world_y, yaw)
        except tk.TclError:
            pass

    def _cancel_pending_pose(self) -> None:
        self._pending_anchor_world = None
        self._render_preview(None, None, None)

    def _install_combobox_binding(self) -> None:
        if self._combobox_binding is not None:
            return
        combobox = getattr(self._sidebar, "_exhibit_combobox", None)
        bind = getattr(combobox, "bind", None) if combobox is not None else None
        if bind is None:
            return
        try:
            self._combobox_binding = bind(
                "<<ComboboxSelected>>",
                self._on_exhibit_changed,
                add="+",
            )
        except tk.TclError:
            self._combobox_binding = None

    def _remove_combobox_binding(self) -> None:
        if self._combobox_binding is None:
            return
        combobox = getattr(self._sidebar, "_exhibit_combobox", None)
        unbind = getattr(combobox, "unbind", None) if combobox is not None else None
        if unbind is not None:
            try:
                unbind("<<ComboboxSelected>>", self._combobox_binding)
            except tk.TclError:
                pass
        self._combobox_binding = None

    def _set_status(self, message: str) -> None:
        if self._status_var is None:
            return
        try:
            self._status_var.set(message)
        except tk.TclError:
            pass

    def _notify_change(self) -> None:
        if self._on_state_changed is None:
            return
        try:
            self._on_state_changed()
        except Exception:
            pass


__all__ = ["PoseTool", "PoseToolError"]
