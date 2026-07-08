from __future__ import annotations

import copy
import math
import tkinter as tk
from pathlib import Path
from typing import Optional, Tuple

import pytest

from museum_pointing_selector_gui.canvas_renderer import AnnotationCanvas
from museum_pointing_selector_gui.data_adapters import load_map_metadata
from museum_pointing_selector_gui.pose_tool import PoseTool
from museum_pointing_selector_gui.sidebar import Sidebar
from museum_pointing_selector_gui.staged_state import AnnotationState
from museum_pointing_selector.annotation_loader import ExhibitAnnotation, ExhibitPose


PGM_PATH: Path = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)

_FIXTURE_CATALOG = type(
    "Catalog",
    (),
    {
        "exhibit_ids": (
            "exhibit_001",
            "exhibit_002",
            "exhibit_003",
        ),
        "source_path": Path("/tmp/pose_tool_test_catalog.yaml"),
        "raw": {"exhibit_ids": list(("exhibit_001", "exhibit_002", "exhibit_003"))},
    },
)


def _pump(root: tk.Tk) -> None:
    root.update_idletasks()
    root.update()


def _select_exhibit(sidebar: Sidebar, exhibit_id: str) -> None:
    sidebar._exhibit_combobox.set(exhibit_id)
    sidebar._on_exhibit_changed(None)
    try:
        sidebar._exhibit_combobox.event_generate("<<ComboboxSelected>>")
    except tk.TclError:
        pass


def _expected_world(
    canvas: AnnotationCanvas, cx: float, cy: float
) -> Tuple[float, float]:
    scale, off_x, off_y = canvas.fit_transform
    img_w, img_h = canvas.image_size
    origin = canvas.map_metadata.origin
    res = canvas.map_metadata.resolution
    u = (cx - off_x) / scale
    v = (cy - off_y) / scale
    world_x = u * res + float(origin[0])
    world_y = (img_h - v) * res + float(origin[1])
    return world_x, world_y


def _find_entry(state: AnnotationState, exhibit_id: str) -> Optional[dict]:
    for entry in state.staged_exhibits:
        if entry.get("id") == exhibit_id:
            return entry
    return None


def _exhibit_count(state: AnnotationState, exhibit_id: str) -> int:
    return sum(
        1 for entry in state.staged_exhibits if entry.get("id") == exhibit_id
    )


def _annotations_from_state(state: AnnotationState) -> list[ExhibitAnnotation]:
    annotations: list[ExhibitAnnotation] = []
    for entry in state.staged_exhibits:
        pose_dict = entry.get("pose") if isinstance(entry, dict) else None
        pose_obj = None
        if isinstance(pose_dict, dict) and "x" in pose_dict and "y" in pose_dict:
            pose_obj = ExhibitPose(
                x=float(pose_dict["x"]),
                y=float(pose_dict["y"]),
                yaw=(
                    float(pose_dict["yaw"])
                    if "yaw" in pose_dict and pose_dict["yaw"] is not None
                    else None
                ),
            )
        annotations.append(
            ExhibitAnnotation(
                id=str(entry.get("id", "")),
                frame=str(entry.get("frame", "map")),
                label=str(entry.get("label", entry.get("id", ""))),
                region=None,
                pose=pose_obj,
                aliases=[],
                description=None,
                metadata={},
            )
        )
    return annotations


@pytest.fixture
def pose_env():
    root = tk.Tk()
    root.title("task-13 pose tool test")
    root.geometry("900x700")
    tool = None
    try:
        metadata = load_map_metadata()
        canvas = AnnotationCanvas(root, width=800, height=600)
        canvas.pack(side="left", fill="both", expand=True)
        _pump(root)
        canvas.render_map(PGM_PATH, metadata)
        _pump(root)

        state = AnnotationState()
        sidebar = Sidebar(root)
        sidebar.refresh_exhibit_list(_FIXTURE_CATALOG)  # type: ignore[arg-type]
        _pump(root)

        def _refresh() -> None:
            canvas.render_annotations(
                _annotations_from_state(state),
                state.selected_annotation_index,
            )

        tool = PoseTool(state=state, canvas=canvas, sidebar=sidebar, on_state_changed=_refresh)
        tool.activate()
        widget = tool.get_pose_editor_widget(parent=root)
        widget.pack(side="right", fill="y", padx=8, pady=8)
        _pump(root)
        yield root, canvas, sidebar, state, tool
    finally:
        if tool is not None:
            try:
                tool.deactivate()
            except Exception:
                pass
        try:
            root.destroy()
        except tk.TclError:
            pass


class TestToolSurface:
    def test_public_handlers_are_callable(self, pose_env) -> None:
        _root, _canvas, _sidebar, _state, tool = pose_env
        assert callable(tool.handle_click)
        assert callable(tool.handle_motion)
        assert callable(tool.handle_delete)
        assert callable(tool.get_selected_index)
        assert callable(tool.set_yaw)
        assert callable(tool.get_yaw)

    def test_yaw_widget_built(self, pose_env) -> None:
        _root, _canvas, _sidebar, _state, tool = pose_env
        assert tool._yaw_var is not None
        assert tool._status_var is not None
        assert tool._apply_button is not None
        assert tool._delete_button is not None

    def test_activate_installs_bindings(self, pose_env) -> None:
        _root, _canvas, _sidebar, _state, tool = pose_env
        assert tool._canvas_click_binding is not None
        assert tool._canvas_motion_binding is not None
        assert tool._canvas_escape_binding is not None
        assert tool._combobox_binding is not None


class TestTwoClickPlacement:
    def test_first_click_sets_anchor_without_staging(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        idx = tool.handle_click(400.0, 300.0)
        _pump(root)
        assert idx is None
        assert _find_entry(state, "exhibit_001") is None
        assert tool._pending_anchor_world is not None

    def test_second_click_returns_valid_staged_index(self, pose_env) -> None:
        root, _canvas, sidebar, _state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        idx = tool.handle_click(450.0, 300.0)
        _pump(root)
        assert isinstance(idx, int) and idx >= 0

    def test_second_click_stages_pose_at_anchor_world_coords(self, pose_env) -> None:
        root, canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        click_x, click_y = 420.0, 280.0
        exp_x, exp_y = _expected_world(canvas, click_x, click_y)
        tool.handle_click(click_x, click_y)
        tool.handle_click(click_x + 40.0, click_y + 20.0)
        _pump(root)
        entry = _find_entry(state, "exhibit_001")
        pose = entry.get("pose")
        assert pose is not None
        assert pose["x"] == pytest.approx(exp_x, abs=1e-6)
        assert pose["y"] == pytest.approx(exp_y, abs=1e-6)

    def test_second_click_attaches_computed_yaw(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_click(400.0, 260.0)
        _pump(root)
        pose = _find_entry(state, "exhibit_001").get("pose")
        assert pose["yaw"] == pytest.approx(math.pi / 2.0, abs=1e-6)

    def test_first_click_and_motion_render_preview(self, pose_env) -> None:
        root, canvas, sidebar, _state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_motion(440.0, 300.0)
        _pump(root)
        line_ids = [iid for iid in canvas.find_all() if canvas.type(iid) == "line"]
        assert line_ids

    def test_second_click_clears_pending_anchor(self, pose_env) -> None:
        root, canvas, sidebar, _state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_motion(440.0, 300.0)
        tool.handle_click(440.0, 300.0)
        _pump(root)
        assert tool._pending_anchor_world is None
        line_ids = [iid for iid in canvas.find_all() if canvas.type(iid) == "line"]
        assert line_ids

    def test_second_click_does_not_duplicate_exhibit(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_click(420.0, 280.0)
        _pump(root)
        tool.handle_click(430.0, 290.0)
        tool.handle_click(470.0, 290.0)
        _pump(root)
        assert _exhibit_count(state, "exhibit_001") == 1

    def test_second_click_flips_state_to_dirty(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        assert not state.is_dirty()
        tool.handle_click(400.0, 300.0)
        tool.handle_click(440.0, 300.0)
        _pump(root)
        assert state.is_dirty()

    def test_escape_cancels_pending_anchor(self, pose_env) -> None:
        root, canvas, sidebar, _state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_motion(440.0, 300.0)
        _pump(root)
        canvas.event_generate("<Escape>")
        _pump(root)
        assert tool._pending_anchor_world is None
        assert canvas._preview_pose is None

    def test_click_with_no_selection_is_noop(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "")
        idx = tool.handle_click(400.0, 300.0)
        _pump(root)
        assert idx is None
        assert _find_entry(state, "exhibit_001") is None

    def test_changing_exhibit_clears_pending_preview(self, pose_env) -> None:
        root, _canvas, sidebar, _state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        _pump(root)
        assert tool._pending_anchor_world is not None
        _select_exhibit(sidebar, "exhibit_002")
        _pump(root)
        assert tool._pending_anchor_world is None


class TestYawApply:
    def _place_pose(
        self,
        root: tk.Tk,
        sidebar: Sidebar,
        state: AnnotationState,
        tool: PoseTool,
    ) -> dict:
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(420.0, 280.0)
        tool.handle_click(450.0, 280.0)
        _pump(root)
        return copy.deepcopy(_find_entry(state, "exhibit_001").get("pose"))

    def test_apply_sets_yaw_when_non_blank(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        before = self._place_pose(root, sidebar, state, tool)
        tool.set_yaw(0.7854)
        tool._on_apply()
        after = _find_entry(state, "exhibit_001").get("pose")
        assert after["x"] == pytest.approx(before["x"], abs=1e-9)
        assert after["y"] == pytest.approx(before["y"], abs=1e-9)
        assert after["yaw"] == pytest.approx(0.7854, abs=1e-9)

    def test_apply_clears_yaw_when_entry_blank(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        self._place_pose(root, sidebar, state, tool)
        tool.set_yaw(None)
        tool._on_apply()
        after = _find_entry(state, "exhibit_001").get("pose")
        assert "yaw" not in after

    def test_invalid_yaw_strings_parsed_as_none(self, pose_env) -> None:
        _root, _canvas, _sidebar, _state, tool = pose_env
        for bad in ("not-a-number", "NaN", "Infinity", "", "  "):
            tool._yaw_var.set(bad)
            assert tool.get_yaw() is None


class TestDelete:
    def test_delete_returns_true(self, pose_env) -> None:
        root, _canvas, sidebar, _state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_click(440.0, 300.0)
        _pump(root)
        assert tool.handle_delete() is True

    def test_delete_removes_exhibit(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_click(440.0, 300.0)
        _pump(root)
        assert _exhibit_count(state, "exhibit_001") == 1
        tool.handle_delete()
        _pump(root)
        assert _exhibit_count(state, "exhibit_001") == 0

    def test_delete_with_no_selection_is_noop(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "")
        before = len(state.staged_exhibits)
        result = tool.handle_delete()
        _pump(root)
        assert result is False
        assert len(state.staged_exhibits) == before

    def test_delete_then_reclick_stages_fresh_entry(self, pose_env) -> None:
        root, _canvas, sidebar, state, tool = pose_env
        _select_exhibit(sidebar, "exhibit_001")
        tool.handle_click(400.0, 300.0)
        tool.handle_click(440.0, 300.0)
        _pump(root)
        tool.handle_delete()
        _pump(root)
        assert _exhibit_count(state, "exhibit_001") == 0
        idx = tool.handle_click(400.0, 300.0)
        _pump(root)
        assert idx is None
        idx = tool.handle_click(440.0, 300.0)
        _pump(root)
        assert isinstance(idx, int)
        assert _exhibit_count(state, "exhibit_001") == 1
