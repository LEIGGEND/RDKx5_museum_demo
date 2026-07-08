"""Headless interaction tests for :class:`RegionTool`.

These tests cover the v1 region-tool contract end-to-end against the
real museum PGM and a clean :class:`AnnotationState`:

* a left-drag on empty canvas stages a new region for the exhibit
  currently selected in the sidebar (create path);
* a second drag on the same exhibit replaces the region (update path);
* a click on an existing region selects the matching exhibit (select
  path);
* a drag on a selected region translates its bounds (move path);
* :meth:`RegionTool.handle_delete` removes the selected exhibit;
* the tool is a no-op when no exhibit is selected.

All mutations flow through :class:`AnnotationState.stage_create` /
:meth:`AnnotationState.stage_update` / :meth:`AnnotationState.stage_delete`
-- the tests never poke at internal helpers, so the staged state is
the single source of truth and the contract under test.

Each test owns its ``tk.Tk`` and destroys it in a ``finally`` block so
no interpreter resources leak across tests.
"""

from __future__ import annotations

import tkinter as tk
from pathlib import Path
from typing import Any, List, Optional, Tuple

import pytest

from museum_pointing_selector_gui.canvas_renderer import AnnotationCanvas
from museum_pointing_selector_gui.data_adapters import (
    Catalog,
    load_map_metadata,
)
from museum_pointing_selector_gui.region_tool import (
    DRAG_THRESHOLD_PX,
    RegionTool,
)
from museum_pointing_selector_gui.sidebar import Sidebar
from museum_pointing_selector_gui.staged_state import AnnotationState


PGM_PATH: Path = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map.pgm"
)


_FIXTURE_CATALOG: Catalog = Catalog(
    exhibit_ids=("exhibit_alpha", "exhibit_beta", "exhibit_gamma"),
    source_path=Path("/tmp/region_tool_test_catalog.yaml"),
    raw={"exhibit_ids": ["exhibit_alpha", "exhibit_beta", "exhibit_gamma"]},
)


# ---------------------------------------------------------------------------
# Local helpers
# ---------------------------------------------------------------------------


def _pump(root: tk.Tk) -> None:
    root.update_idletasks()
    root.update()


def _region_dict(entry: Any) -> Optional[dict]:
    region = entry.get("region") if isinstance(entry, dict) else None
    return region if isinstance(region, dict) else None


def _world_to_canvas(
    canvas: AnnotationCanvas, metadata: Any, wx: float, wy: float
) -> Tuple[float, float]:
    scale, offset_x, offset_y = canvas.fit_transform
    img_w, img_h = canvas.image_size
    res = float(metadata.resolution)
    origin_x, origin_y, _ = metadata.origin
    u = (wx - origin_x) / res
    v = img_h - (wy - origin_y) / res
    return (offset_x + u * scale, offset_y + v * scale)


def _select_exhibit(sidebar: Sidebar, exhibit_id: str) -> None:
    sidebar._exhibit_combobox.set(exhibit_id)
    sidebar._on_exhibit_changed(None)


def _entry_region(entry: Any) -> Optional[Tuple[float, float, float, float]]:
    region = _region_dict(entry)
    if not isinstance(region, dict):
        return None
    try:
        return (
            float(region["x_min"]),
            float(region["y_min"]),
            float(region["x_max"]),
            float(region["y_max"]),
        )
    except (KeyError, TypeError, ValueError):
        return None


# ---------------------------------------------------------------------------
# Fixture
# ---------------------------------------------------------------------------


@pytest.fixture
def region_env():
    """A fresh Tk root, canvas, sidebar, state, and a wired RegionTool.

    Yields ``(root, canvas, sidebar, state, tool, metadata)``. The
    root is destroyed in teardown so no interpreter resources leak
    across tests.
    """
    root = tk.Tk()
    root.title("task-13 region tool test")
    root.geometry("900x700")
    try:
        metadata = load_map_metadata()
        canvas = AnnotationCanvas(root, width=800, height=600)
        canvas.pack(fill="both", expand=True)
        _pump(root)
        canvas.render_map(PGM_PATH, metadata)
        _pump(root)

        state = AnnotationState()
        sidebar = Sidebar(root)
        sidebar.refresh_exhibit_list(_FIXTURE_CATALOG)
        _select_exhibit(sidebar, "exhibit_alpha")

        tool = RegionTool(
            state=state,
            canvas=canvas,
            sidebar=sidebar,
            on_state_changed=None,
        )
        tool.activate()
        yield root, canvas, sidebar, state, tool, metadata
    finally:
        try:
            tool.deactivate()
        except Exception:
            pass
        try:
            root.destroy()
        except tk.TclError:
            pass


# ---------------------------------------------------------------------------
# Tool surface
# ---------------------------------------------------------------------------


class TestToolSurface:
    """The tool exposes the public handle_* surface pinned by Task 9."""

    def test_public_handlers_are_callable(self, region_env) -> None:
        _root, _canvas, _sidebar, _state, tool, _meta = region_env
        assert callable(tool.handle_button_down)
        assert callable(tool.handle_drag)
        assert callable(tool.handle_button_up)
        assert callable(tool.handle_delete)
        assert callable(tool.get_selected_index)

    def test_drag_threshold_is_three_pixels(self, region_env) -> None:
        _root, _canvas, _sidebar, _state, tool, _meta = region_env
        assert DRAG_THRESHOLD_PX == 3

    def test_activate_installs_canvas_bindings(self, region_env) -> None:
        _root, _canvas, _sidebar, _state, tool, _meta = region_env
        assert tool._binding_button_down is not None
        assert tool._binding_motion is not None
        assert tool._binding_hover_motion is not None
        assert tool._binding_button_up is not None
        assert tool._binding_delete is not None
        assert tool._binding_escape is not None


# ---------------------------------------------------------------------------
# Create (drag on empty canvas)
# ---------------------------------------------------------------------------


class TestDragToCreate:
    """A left-drag on empty canvas stages a new region for the
    exhibit currently selected in the sidebar."""

    def test_first_drag_grows_staged_list_by_one(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        before = len(state.staged_exhibits)
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        assert len(state.staged_exhibits) == before + 1, (
            f"first drag on empty canvas must stage one new entry, "
            f"before={before} after={len(state.staged_exhibits)}"
        )

    def test_new_entry_has_the_selected_exhibit_id(
        self, region_env
    ) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        new_idx = tool.get_selected_index()
        assert isinstance(new_idx, int) and 0 <= new_idx < len(state.staged_exhibits)
        entry = state.staged_exhibits[new_idx]
        assert isinstance(entry, dict)
        assert entry.get("id") == "exhibit_alpha", (
            f"new entry must carry the selected exhibit id, got {entry.get('id')!r}"
        )

    def test_new_region_has_all_four_bounds(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        new_idx = tool.get_selected_index()
        assert isinstance(new_idx, int)
        region = _region_dict(state.staged_exhibits[new_idx])
        assert isinstance(region, dict)
        for key in ("x_min", "y_min", "x_max", "y_max"):
            assert key in region, f"region missing key {key!r}"
            assert isinstance(region[key], (int, float))
            assert -1e6 < float(region[key]) < 1e6, (
                f"region {key}={region[key]!r} is unreasonable"
            )

    def test_drag_create_renders_live_preview_before_release(self, region_env) -> None:
        root, canvas, _sidebar, _state, tool, _meta = region_env
        before = len(canvas.find_all())
        tool.handle_button_down(120, 120)
        tool.handle_drag(220, 220)
        _pump(root)
        after = len(canvas.find_all())
        assert after > before

    def test_new_region_min_le_max(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        new_idx = tool.get_selected_index()
        assert isinstance(new_idx, int)
        region = _region_dict(state.staged_exhibits[new_idx])
        assert region["x_min"] <= region["x_max"]
        assert region["y_min"] <= region["y_max"]

    def test_selection_fields_updated_after_create(
        self, region_env
    ) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        assert state.selected_exhibit_id == "exhibit_alpha"
        assert state.selected_annotation_index is not None

    def test_create_populates_box_metadata_and_center(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        entry = state.staged_exhibits[tool.get_selected_index()]
        metadata = entry.get("metadata")
        assert isinstance(metadata, dict)
        box = metadata.get("exhibit_box")
        center = metadata.get("exhibit_position")
        assert isinstance(box, dict)
        assert isinstance(center, dict)
        for key in ("center_x", "center_y", "width", "height", "yaw"):
            assert key in box
        for key in ("x", "y"):
            assert key in center

    def test_escape_cancels_pending_rotation_preview(self, region_env) -> None:
        root, canvas, _sidebar, _state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        assert tool._pending_rotation_box is not None
        canvas.event_generate("<Escape>")
        _pump(root)
        assert tool._pending_rotation_box is None

    def test_second_click_updates_box_rotation_metadata(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        tool.handle_button_down(260, 160)
        entry = state.staged_exhibits[tool.get_selected_index()]
        metadata = entry.get("metadata")
        assert isinstance(metadata, dict)
        box = metadata.get("exhibit_box")
        assert isinstance(box, dict)
        assert float(box["yaw"]) != pytest.approx(0.0, abs=1e-6)

    def test_create_writes_required_schema_fields(
        self, region_env
    ) -> None:
        """A fresh entry must carry the fields the validator requires
        so the staged list can survive a save round-trip."""
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        new_idx = tool.get_selected_index()
        entry = state.staged_exhibits[new_idx]
        for required in ("id", "frame", "label", "region"):
            assert required in entry, (
                f"new entry missing required field {required!r}, "
                f"keys={list(entry.keys())}"
            )

    def test_second_drag_on_same_exhibit_replaces_region(
        self, region_env
    ) -> None:
        """A second drag on the same exhibit must route through
        ``stage_update``, not ``stage_create`` -- the count must
        stay at 1 and the region must change."""
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        tool.handle_button_down(120, 120)
        tool.handle_drag(170, 170)
        tool.handle_button_up(220, 220)
        _pump(_root)
        first_idx = tool.get_selected_index()
        first_region = _entry_region(state.staged_exhibits[first_idx])
        assert first_region is not None

        tool.handle_button_down(125, 125)
        tool.handle_drag(180, 180)
        tool.handle_button_up(215, 215)
        _pump(_root)
        assert len(state.staged_exhibits) == 1, (
            "second drag on same exhibit must not duplicate the entry"
        )
        second_region = _entry_region(state.staged_exhibits[first_idx])
        assert second_region is not None
        # The new region is centred on a different canvas pixel; the
        # world bounds must move. We don't pin the exact delta
        # (the canvas->world math is the renderer's responsibility)
        # but the region must not be byte-identical to the first one.
        assert second_region != first_region, (
            "second drag must produce a different region"
        )


# ---------------------------------------------------------------------------
# Select (click on an existing region)
# ---------------------------------------------------------------------------


class TestClickToSelect:
    """A click on an existing region must update the state's
    selected exhibit id and annotation index."""

    def _stage_second_region(self, state: AnnotationState) -> None:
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

    def test_click_inside_region_selects_it(self, region_env) -> None:
        root, canvas, _sidebar, state, tool, metadata = region_env
        self._stage_second_region(state)
        # Centre of the (1, 1) -- (2, 2) region is (1.5, 1.5).
        cx_hit, cy_hit = _world_to_canvas(canvas, metadata, 1.5, 1.5)
        tool.handle_button_down(cx_hit, cy_hit)
        tool.handle_button_up(cx_hit, cy_hit)
        _pump(root)
        assert state.selected_exhibit_id == "exhibit_beta", (
            f"click on exhibit_beta's region must select it, "
            f"got {state.selected_exhibit_id!r}"
        )

    def test_click_selects_correct_index(self, region_env) -> None:
        root, canvas, _sidebar, state, tool, metadata = region_env
        self._stage_second_region(state)
        cx_hit, cy_hit = _world_to_canvas(canvas, metadata, 1.5, 1.5)
        tool.handle_button_down(cx_hit, cy_hit)
        tool.handle_button_up(cx_hit, cy_hit)
        _pump(root)
        beta_idx = tool.get_selected_index()
        assert isinstance(beta_idx, int)
        assert state.staged_exhibits[beta_idx].get("id") == "exhibit_beta"
        assert state.selected_annotation_index == beta_idx


# ---------------------------------------------------------------------------
# Move (drag-to-translate a selected region)
# ---------------------------------------------------------------------------


class TestDragToMove:
    """A drag on a selected region must translate the region bounds
    via ``stage_update``."""

    def test_drag_translates_region_positively(self, region_env) -> None:
        root, canvas, _sidebar, state, tool, metadata = region_env
        self._stage_second_region(state) if False else None
        # Setup: stage exhibit_beta with a clean world-region.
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
        beta_idx = next(
            i
            for i, e in enumerate(state.staged_exhibits)
            if e.get("id") == "exhibit_beta"
        )
        cx_hit, cy_hit = _world_to_canvas(canvas, metadata, 1.5, 1.5)

        render_log: List[int] = []
        original_render = canvas.render_annotations
        def _wrapping_render(annotations, selected_index=None):
            render_log.append(len(list(annotations) or []))
            return original_render(annotations, selected_index)
        canvas.render_annotations = _wrapping_render  # type: ignore[assignment]

        tool.handle_button_down(cx_hit, cy_hit)
        render_log.clear()
        tool.handle_drag(cx_hit + 40, cy_hit)
        # Live preview must call render_annotations at least once.
        assert len(render_log) >= 1, (
            f"drag-to-move must render a live preview, got log={render_log}"
        )
        tool.handle_button_up(cx_hit + 40, cy_hit)
        _pump(root)

        moved_region = _region_dict(state.staged_exhibits[beta_idx])
        assert isinstance(moved_region, dict), (
            "moved entry must still carry a region dict"
        )
        # Positive drag on the canvas in +x must shift the world
        # region in +x as well, regardless of the map's y-flip.
        assert moved_region["x_min"] > 1.0, (
            f"x_min must increase after a +x drag, got {moved_region['x_min']}"
        )

    def test_move_preserves_region_size(self, region_env) -> None:
        """Translate-only: the region's width and height must not change."""
        root, canvas, _sidebar, state, tool, metadata = region_env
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
        beta_idx = next(
            i
            for i, e in enumerate(state.staged_exhibits)
            if e.get("id") == "exhibit_beta"
        )
        cx_hit, cy_hit = _world_to_canvas(canvas, metadata, 1.5, 1.5)
        tool.handle_button_down(cx_hit, cy_hit)
        tool.handle_drag(cx_hit + 40, cy_hit + 20)
        tool.handle_button_up(cx_hit + 40, cy_hit + 20)
        _pump(root)
        region = _region_dict(state.staged_exhibits[beta_idx])
        assert region is not None
        width = region["x_max"] - region["x_min"]
        height = region["y_max"] - region["y_min"]
        assert width == pytest.approx(1.0, abs=1e-6), (
            f"width must stay ~1.0, got {width}"
        )
        assert height == pytest.approx(1.0, abs=1e-6), (
            f"height must stay ~1.0, got {height}"
        )


# ---------------------------------------------------------------------------
# Delete
# ---------------------------------------------------------------------------


class TestDelete:
    """``handle_delete`` removes the selected exhibit."""

    def _select_beta(
        self, state: AnnotationState, tool: RegionTool
    ) -> int:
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
        beta_idx = next(
            i
            for i, e in enumerate(state.staged_exhibits)
            if e.get("id") == "exhibit_beta"
        )
        state.selected_annotation_index = beta_idx
        state.selected_exhibit_id = "exhibit_beta"
        return beta_idx

    def test_delete_returns_true_when_selection_present(
        self, region_env
    ) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        self._select_beta(state, tool)
        assert tool.handle_delete() is True, (
            "handle_delete must return True when an exhibit is selected"
        )

    def test_delete_shrinks_staged_list_by_one(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        self._select_beta(state, tool)
        before = len(state.staged_exhibits)
        tool.handle_delete()
        _pump(_root)
        assert len(state.staged_exhibits) == before - 1, (
            f"delete must remove exactly one entry, "
            f"before={before} after={len(state.staged_exhibits)}"
        )

    def test_delete_removes_the_selected_exhibit(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        self._select_beta(state, tool)
        tool.handle_delete()
        _pump(_root)
        ids = [
            e.get("id")
            for e in state.staged_exhibits
            if isinstance(e, dict)
        ]
        assert "exhibit_beta" not in ids, (
            f"selected exhibit must be gone after delete, ids={ids}"
        )

    def test_delete_clears_selection_fields(self, region_env) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        self._select_beta(state, tool)
        tool.handle_delete()
        _pump(_root)
        assert state.selected_exhibit_id is None
        assert state.selected_annotation_index is None
        assert tool.get_selected_index() is None

    def test_delete_returns_false_with_no_selection(
        self, region_env
    ) -> None:
        _root, _canvas, _sidebar, state, tool, _meta = region_env
        state.selected_exhibit_id = None
        state.selected_annotation_index = None
        before = len(state.staged_exhibits)
        result = tool.handle_delete()
        assert result is False, (
            f"delete with no selection must return False, got {result!r}"
        )
        assert len(state.staged_exhibits) == before, (
            "delete with no selection must not mutate the staged list"
        )


# ---------------------------------------------------------------------------
# No-op paths
# ---------------------------------------------------------------------------


class TestNoExhibitSelected:
    """The tool is a no-op when the sidebar reports no selection."""

    def test_create_does_not_stage_when_no_exhibit_selected(
        self, region_env
    ) -> None:
        root, _canvas, sidebar, state, tool, _meta = region_env
        _select_exhibit(sidebar, "")
        state.selected_exhibit_id = None
        before = len(state.staged_exhibits)
        tool.handle_button_down(300, 300)
        tool.handle_drag(320, 320)
        tool.handle_button_up(340, 340)
        _pump(root)
        assert len(state.staged_exhibits) == before, (
            f"drag with no exhibit selected must be a no-op, "
            f"before={before} after={len(state.staged_exhibits)}"
        )
