"""Real launcher for the museum annotator GUI.

This module is the entry point installed as the ``museum_annotator_gui``
console script. It builds the root ``tk.Tk`` window, loads the museum
catalog (``museum_guide.yaml``), the museum map
(``museum_map.yaml`` + ``museum_map.pgm``) and the operator-authored
semantic map (``semantic_map.yaml``), then constructs and wires
together the sidebar, the annotation canvas, the region / pose tools,
and the :class:`~museum_pointing_selector_gui.gui_shell.AnnotationApp`
shell that owns the save / reload / close flow.

The shell produced here is a real, usable annotation GUI -- not the
100 ms scaffold that the previous version of this file shipped. The
launcher intentionally does not contain any of the editor semantics
themselves: it only wires together the existing modules so the
``AnnotationApp`` / sidebar / canvas / tools / bridge contract
documented elsewhere in the package keeps its testable shape.

Two launch paths are supported:

* ``ros2 run museum_pointing_selector_gui museum_annotator_gui`` --
  the console script entry point declared in ``setup.py``.
* ``python3 -m museum_pointing_selector_gui`` -- the shim in
  :mod:`museum_pointing_selector_gui.__main__` calls
  :func:`main` with no arguments and the package falls back to the
  hard-coded default paths under
  ``/root/robot_ws/src/{museum_guide,museum_pointing_selector,originbot_navigation}``.

Boundary rules
--------------

* No new schema / data shapes are introduced. The launcher only
  consumes the existing :mod:`museum_pointing_selector_gui.data_adapters`
  and :mod:`museum_pointing_selector_gui.map_loader` surfaces; the
  file it ultimately writes is the operator's
  ``semantic_map.yaml`` through the existing
  :class:`~museum_pointing_selector_gui.write_bridge.WriteBridge`
  and the package validator.
* No new external dependencies. ``argparse`` and ``tkinter`` are
  standard library; the rest is the package's own modules.
* ``museum_guide.yaml`` is read-only. The launcher reads
  ``museum_guide.ros__parameters.exhibit_ids`` to populate the
  sidebar dropdown but never writes to it.
"""

from __future__ import annotations

import argparse
import copy
import math
import os
import threading
import sys
import tkinter as tk
from pathlib import Path
from tkinter import messagebox
from typing import Any, Iterable, List, Optional, Sequence

import yaml

from museum_pointing_selector.annotation_loader import (
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
)

from .canvas_renderer import AnnotationCanvas
from .data_adapters import (
    load_catalog,
    load_map_metadata,
    load_semantic_map_from_loader,
)
from .data_adapters.catalog_adapter import DEFAULT_CATALOG_YAML
from .data_adapters.map_adapter import DEFAULT_MAP_YAML
from .data_adapters.semantic_map_adapter import (
    DEFAULT_SEMANTIC_MAP_SCHEMA,
    DEFAULT_SEMANTIC_MAP_YAML,
)
from .gui_shell import AnnotationApp, DEFAULT_SCHEMA_PATH
from .map_loader import read_pgm_dimensions, resolve_image_path
from .localization_client import LocalizationClientError, Ros2CliLocalizationClient
from .navigation_client import (
    NavigationCanceledError,
    NavigationClientError,
    Ros2CliNavigationClient,
)
from .pose_tool import PoseTool
from .region_tool import RegionTool
from .sidebar import Sidebar
from .staged_state import AnnotationState
from .write_bridge import WriteBridge


# ---------------------------------------------------------------------------
# Module constants
# ---------------------------------------------------------------------------


TITLE: str = "Museum Annotator"
"""Default window title shown in the title bar."""

GEOMETRY: str = "1200x800"
"""Default Tk geometry string for the root window."""

CANVAS_MIN_WIDTH: int = 320
CANVAS_MIN_HEIGHT: int = 240
WINDOW_MIN_WIDTH: int = 800
WINDOW_MIN_HEIGHT: int = 600
WINDOW_MARGIN_PX: int = 32
LOCALIZATION_TIMEOUT_SEC: float = 60.0
NAVIGATION_TIMEOUT_SEC: float = 300.0
STATUS_MESSAGE_MAX_CHARS: int = 160


def _resolve_geometry_for_screen(
    root: tk.Tk,
    geometry: str,
) -> tuple[str, int, int]:
    try:
        size_token = geometry.split("+", 1)[0]
        width_token, height_token = size_token.split("x", 1)
        target_width = int(width_token)
        target_height = int(height_token)
    except (AttributeError, ValueError):
        target_width = 1200
        target_height = 800

    screen_width = max(int(root.winfo_screenwidth()), 1)
    screen_height = max(int(root.winfo_screenheight()), 1)
    max_width = max(CANVAS_MIN_WIDTH, screen_width - WINDOW_MARGIN_PX)
    max_height = max(CANVAS_MIN_HEIGHT, screen_height - WINDOW_MARGIN_PX)
    min_width = min(WINDOW_MIN_WIDTH, max_width)
    min_height = min(WINDOW_MIN_HEIGHT, max_height)

    width = min(max(target_width, min_width), max_width)
    height = min(max(target_height, min_height), max_height)
    pos_x = max((screen_width - width) // 2, 0)
    pos_y = max((screen_height - height) // 2, 0)
    return f"{width}x{height}+{pos_x}+{pos_y}", min_width, min_height


def _truncate_status_message(message: object, *, limit: int = STATUS_MESSAGE_MAX_CHARS) -> str:
    text = ' '.join(str(message).split())
    if len(text) <= limit:
        return text
    return text[: max(0, limit - 3)] + '...'


def _discover_map_choices(
    current_map_yaml: Path,
) -> list[tuple[str, Path]]:
    maps_dir = current_map_yaml.expanduser().resolve().parent
    if not maps_dir.is_dir():
        return [(current_map_yaml.name, current_map_yaml.expanduser().resolve())]
    candidates = sorted(maps_dir.glob("museum_map*.yaml"))
    seen: set[Path] = set()
    choices: list[tuple[str, Path]] = []
    for candidate in [current_map_yaml.expanduser().resolve(), *candidates]:
        resolved = candidate.expanduser().resolve()
        if resolved in seen or not resolved.is_file():
            continue
        seen.add(resolved)
        choices.append((resolved.stem, resolved))
    return choices


def _derived_semantic_map_path(map_yaml_path: Path) -> Path:
    resolved_map = map_yaml_path.expanduser().resolve()
    semantic_dir = DEFAULT_SEMANTIC_MAP_YAML.expanduser().resolve().parent
    if resolved_map.stem == "museum_map":
        return DEFAULT_SEMANTIC_MAP_YAML.expanduser().resolve()
    return semantic_dir / f"semantic_map_{resolved_map.stem}.yaml"


def _map_bounds_document(map_yaml_path: Path) -> dict[str, Any]:
    metadata = load_map_metadata(map_yaml_path)
    image_path = resolve_image_path(map_yaml_path)
    width, height, _maxval = read_pgm_dimensions(image_path)
    origin_x, origin_y, _origin_yaw = metadata.origin
    resolution = float(metadata.resolution)
    return {
        "frame": "map",
        "x_min": float(origin_x),
        "y_min": float(origin_y),
        "x_max": float(origin_x) + float(width) * resolution,
        "y_max": float(origin_y) + float(height) * resolution,
    }


def _ensure_semantic_map_exists(semantic_map_path: Path, map_yaml_path: Path) -> Path:
    target = semantic_map_path.expanduser().resolve()
    if target.is_file():
        return target
    target.parent.mkdir(parents=True, exist_ok=True)
    document = {
        "schema_version": "1.0.0",
        "map_source": map_yaml_path.expanduser().resolve().stem,
        "bounds": _map_bounds_document(map_yaml_path),
        "exhibits": [],
    }
    target.write_text(
        yaml.safe_dump(
            document,
            allow_unicode=True,
            sort_keys=False,
            default_flow_style=False,
            width=4096,
        ),
        encoding="utf-8",
    )
    return target


# ---------------------------------------------------------------------------
# CLI parsing
# ---------------------------------------------------------------------------


def _parse_argv(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    """Parse CLI flags and apply the package-level defaults.

    The defaults match the canonical files shipped with the robot so
    ``ros2 run museum_pointing_selector_gui museum_annotator_gui`` with
    no arguments opens a window against the real data.
    """
    parser = argparse.ArgumentParser(
        prog="museum_annotator_gui",
        description=(
            "Standalone Tk annotator GUI for the museum pointing "
            "selector. Loads the museum catalog, the museum map, and "
            "the operator-authored semantic map, then opens a window "
            "for editing. Writes are flushed back to the semantic map "
            "through the existing validator / atomic-write contract."
        ),
    )
    parser.add_argument(
        "--semantic-map",
        type=Path,
        default=None,
        help=(
            "Optional override for the operator-authored semantic-map YAML. "
            "When omitted, the GUI derives one semantic-map file per selected map. "
            f"Legacy default for museum_map is {DEFAULT_SEMANTIC_MAP_YAML}."
        ),
    )
    parser.add_argument(
        "--schema",
        type=Path,
        default=DEFAULT_SCHEMA_PATH,
        help=(
            "Path to the semantic_map.schema.yaml used by the "
            f"validator. Default: {DEFAULT_SCHEMA_PATH}"
        ),
    )
    parser.add_argument(
        "--map-yaml",
        type=Path,
        default=DEFAULT_MAP_YAML,
        help=(
            "Path to the museum_map.yaml metadata file. "
            f"Default: {DEFAULT_MAP_YAML}"
        ),
    )
    parser.add_argument(
        "--map-pgm",
        type=Path,
        default=None,
        help=(
            "Optional override for the map PGM image path. Defaults "
            "to the 'image' field declared inside the museum_map.yaml "
            "(relative paths are resolved against the YAML's "
            "directory, per the ROS 2 map_server convention)."
        ),
    )
    parser.add_argument(
        "--fullscreen",
        action="store_true",
        help="Open the window in fullscreen mode.",
    )
    return parser.parse_args(argv)


# ---------------------------------------------------------------------------
# Dict -> typed annotation converter
# ---------------------------------------------------------------------------


def _coerce_region(region: Any) -> Optional[ExhibitRegion]:
    """Return an :class:`ExhibitRegion` for ``region`` or ``None``.

    Returns ``None`` for missing / non-dict entries and for entries
    that do not coerce to four finite floats. Mirrors the defensive
    parsing the :class:`region_tool.RegionTool` applies when staging
    a brand-new exhibit.
    """
    if not isinstance(region, dict):
        return None
    try:
        x_min = float(region["x_min"])
        y_min = float(region["y_min"])
        x_max = float(region["x_max"])
        y_max = float(region["y_max"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (
        math.isfinite(x_min)
        and math.isfinite(y_min)
        and math.isfinite(x_max)
        and math.isfinite(y_max)
    ):
        return None
    return ExhibitRegion(
        x_min=x_min, y_min=y_min, x_max=x_max, y_max=y_max
    )


def _coerce_pose(pose: Any) -> Optional[ExhibitPose]:
    """Return an :class:`ExhibitPose` for ``pose`` or ``None``.

    ``yaw`` is optional -- a blank / non-finite yaw is dropped from
    the resulting object so the validator's optional-field rule
    is preserved.
    """
    if not isinstance(pose, dict):
        return None
    try:
        x = float(pose["x"])
        y = float(pose["y"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    yaw_obj: Optional[float] = None
    yaw_raw = pose.get("yaw")
    if isinstance(yaw_raw, (int, float)) and not isinstance(yaw_raw, bool):
        yaw_f = float(yaw_raw)
        if math.isfinite(yaw_f):
            yaw_obj = yaw_f
    return ExhibitPose(x=x, y=y, yaw=yaw_obj)


def _build_exhibit_annotations(
    entries: Iterable[Any],
) -> List[ExhibitAnnotation]:
    """Convert staged-exhibit dicts into :class:`ExhibitAnnotation` objects.

    The canvas reads pose / region via ``getattr`` with permissive
    fallbacks; this converter still rejects obviously broken
    entries (e.g. ``x`` missing on a pose) so the canvas never has
    to draw garbage.
    """
    out: List[ExhibitAnnotation] = []
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        region_obj = _coerce_region(entry.get("region"))
        pose_obj = _coerce_pose(entry.get("pose"))
        aliases_raw = entry.get("aliases") or []
        if not isinstance(aliases_raw, list):
            aliases_raw = []
        aliases_clean = [a for a in aliases_raw if isinstance(a, str)]
        metadata_raw = entry.get("metadata") or {}
        if not isinstance(metadata_raw, dict):
            metadata_raw = {}
        out.append(
            ExhibitAnnotation(
                id=str(entry.get("id", "")),
                frame=str(entry.get("frame", "map")),
                label=str(entry.get("label", "")),
                region=region_obj,
                pose=pose_obj,
                aliases=aliases_clean,
                description=entry.get("description"),
                metadata=dict(metadata_raw),
            )
        )
    return out


# ---------------------------------------------------------------------------
# Launcher
# ---------------------------------------------------------------------------


class _Launcher:
    """Encapsulates the wired GUI so :func:`main` can stay a small driver.

    Construction does all the I/O -- catalog, map, semantic map, the
    staged state, the write bridge, the root window, the canvas, the
    sidebar, the region / pose tools, and the
    :class:`AnnotationApp` shell. :meth:`run` starts the Tk mainloop.
    The launcher never calls ``mainloop`` in its constructor; that
    keeps the construction phase synchronous and exception-safe.
    """

    def __init__(
        self,
        *,
        semantic_map_path: Optional[Path],
        schema_path: Path,
        map_yaml_path: Path,
        map_pgm_path: Optional[Path],
        title: str,
        geometry: str,
        fullscreen: bool,
    ) -> None:
        # ---- 1. Catalog (read-only museum_guide.yaml) ----------------
        catalog = load_catalog()

        # ---- 2. Map metadata + resolved PGM path ---------------------
        resolved_map_yaml_path = map_yaml_path.expanduser().resolve()
        map_metadata = load_map_metadata(resolved_map_yaml_path)
        if map_pgm_path is not None:
            pgm_path = map_pgm_path.expanduser().resolve()
            if not pgm_path.is_file():
                raise FileNotFoundError(
                    f"--map-pgm override does not exist: {pgm_path}"
                )
        else:
            pgm_path = resolve_image_path(resolved_map_yaml_path)

        resolved_semantic_map_path = (
            semantic_map_path.expanduser().resolve()
            if semantic_map_path is not None
            else _derived_semantic_map_path(resolved_map_yaml_path)
        )
        resolved_semantic_map_path = _ensure_semantic_map_exists(
            resolved_semantic_map_path,
            resolved_map_yaml_path,
        )

        # ---- 3. Staged state loaded from the operator's semantic map -
        # ``museum_guide.yaml`` is read-only; the semantic map is the
        # only file the launcher ever writes to (via WriteBridge on
        # Save).
        state = AnnotationState()
        state.load_from_file(resolved_semantic_map_path)

        # ---- 4. Validator-guarded save / reload bridge --------------
        bridge = WriteBridge(schema_path=schema_path)
        localization_client = Ros2CliLocalizationClient()
        navigation_client = Ros2CliNavigationClient(
            request_timeout_sec=NAVIGATION_TIMEOUT_SEC,
        )

        # ---- 5. Root window ------------------------------------------
        # The launcher owns the root it creates. ``AnnotationApp``
        # is told the root already exists so it does not create a
        # second one; the launcher's :meth:`destroy` then tears the
        # root down on shutdown (or after a test teardown). Without
        # this ownership the Tk image pool leaks across multiple
        # launcher constructions, and the process holds the root
        # alive until the interpreter exits.
        self._owns_root: bool = True
        root = tk.Tk()
        root.title(title)
        resolved_geometry, min_width, min_height = _resolve_geometry_for_screen(
            root, geometry
        )
        root.geometry(resolved_geometry)
        if fullscreen:
            try:
                root.attributes("-fullscreen", True)
            except tk.TclError:
                # Headless / non-X11 platforms may reject the
                # attribute; carry on with a normal window so the
                # GUI is still usable.
                pass
        root.minsize(min_width, min_height)

        # ---- 6. Canvas (renders the PGM + the staged annotations) ---
        canvas = AnnotationCanvas(
            root,
            width=900,
            height=700,
        )

        # ---- 7. Sidebar (catalog-aware exhibit / tool controls) -----
        map_choices = _discover_map_choices(resolved_map_yaml_path)
        sidebar = Sidebar(root, catalog=catalog, available_maps=map_choices)
        sidebar.set_current_map(resolved_map_yaml_path)

        # ---- 8. AnnotationApp -- owns the window + sidebar + state --
        # The app's ``__init__`` grids the sidebar at column 0, row 0
        # and configures the row/column constraints. We grid the
        # canvas into column 1 ourselves and make column 1
        # stretchable so the canvas fills the remaining space.
        app = AnnotationApp(
            root=root,
            state=state,
            bridge=bridge,
            sidebar=sidebar,
            title=title,
            geometry=resolved_geometry,
        )

        canvas.grid(row=0, column=1, sticky="nsew", padx=0, pady=0)
        root.columnconfigure(1, weight=1)
        root.columnconfigure(0, minsize=240)

        # Render the map + the loaded annotations on the canvas.
        # ``render_map`` clears any prior overlays, so the order is
        # map-first / annotations-second regardless of prior state.
        canvas.render_map(pgm_path, map_metadata)
        initial_annotations = _build_exhibit_annotations(state.staged_exhibits)
        canvas.render_annotations(
            initial_annotations, state.selected_annotation_index
        )
        canvas.set_robot_pose(None, None, None)

        def _update_cursor_status(event: Any) -> None:
            try:
                world = canvas.canvas_to_world(event.x, event.y)
            except (AttributeError, tk.TclError, ValueError):
                world = None
            if world is None:
                sidebar.set_cursor_position(None)
                return
            world_x, world_y = world
            sidebar.set_cursor_position(
                f"Cursor: map x={world_x:.3f}, y={world_y:.3f}"
            )

        def _clear_cursor_status(_event: Any) -> None:
            sidebar.set_cursor_position(None)

        canvas.bind("<Motion>", _update_cursor_status, add="+")
        canvas.bind("<Leave>", _clear_cursor_status, add="+")

        # ---- 9. Region / pose tools (with state-change hook) -------
        def _refresh() -> None:
            """Redraw the canvas + sidebar after a staged edit."""
            try:
                annotations = _build_exhibit_annotations(
                    state.staged_exhibits
                )
                selected_index = state.selected_annotation_index
                if selected_index is not None and (
                    selected_index < 0
                    or selected_index >= len(annotations)
                ):
                    selected_index = None
                canvas.render_annotations(annotations, selected_index)
            except (tk.TclError, ValueError):
                pass
            try:
                app._refresh_sidebar()
            except tk.TclError:
                pass

        def _load_selected_map(new_map_yaml_path: Path) -> None:
            nonlocal map_metadata, pgm_path
            if state.is_dirty():
                proceed = app.dialogs.askyesno(
                    "Discard staged edits?",
                    "There are unsaved staged edits. Switching maps will discard them and load the annotation file for the selected map. Continue?",
                )
                if not proceed:
                    return
            try:
                resolved_map_yaml = new_map_yaml_path.expanduser().resolve()
                next_semantic_map = _ensure_semantic_map_exists(
                    _derived_semantic_map_path(resolved_map_yaml),
                    resolved_map_yaml,
                )
                next_metadata = load_map_metadata(resolved_map_yaml)
                next_pgm_path = resolve_image_path(resolved_map_yaml)
                state.load_from_file(next_semantic_map)
                canvas.render_map(next_pgm_path, next_metadata)
                map_metadata = next_metadata
                pgm_path = next_pgm_path
                sidebar.set_current_map(resolved_map_yaml)
                state.selected_exhibit_id = sidebar.get_selected_exhibit_id().strip() or None
                _refresh()
            except Exception as exc:
                sidebar.set_error(f"Map load failed: {_truncate_status_message(exc)}")
                return
            sidebar.set_error(None)

        def _sync_pose_editor_from_selection(*_args: Any) -> None:
            try:
                pose_tool.set_yaw(pose_tool._current_pose_yaw())
            except (AttributeError, tk.TclError):
                pass

        self._localization_running = False
        self._navigation_running = False
        self._navigation_cancel_event: Optional[threading.Event] = None

        def _schedule_on_ui(callback: Any) -> None:
            try:
                root.after(0, callback)
            except (tk.TclError, RuntimeError):
                pass

        def _set_localization_status(message: str) -> None:
            try:
                sidebar.set_localization_status(message)
            except tk.TclError:
                pass

        def _apply_robot_pose(x: float, y: float, yaw: float) -> None:
            try:
                canvas.set_robot_pose(x, y, yaw)
                sidebar.set_localization_status(
                    f'Robot pose: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}'
                )
            except tk.TclError:
                pass

        def _set_navigation_status(message: str) -> None:
            try:
                sidebar.set_navigation_status(message)
            except tk.TclError:
                pass

        def _finish_localization() -> None:
            self._localization_running = False
            try:
                sidebar.set_localization_busy(False)
            except tk.TclError:
                pass

        def _finish_navigation() -> None:
            self._navigation_running = False
            self._navigation_cancel_event = None
            try:
                sidebar.set_navigation_busy(False)
            except tk.TclError:
                pass

        def _selected_exhibit_navigation_target() -> tuple[str, str, ExhibitPose]:
            exhibit_id = sidebar.get_selected_exhibit_id().strip()
            if not exhibit_id:
                raise NavigationClientError('select an exhibit before starting navigation')
            for entry in state.staged_exhibits:
                if entry.get('id') != exhibit_id:
                    continue
                pose = _coerce_pose(entry.get('pose'))
                if pose is None:
                    raise NavigationClientError(
                        f'selected exhibit {exhibit_id} does not have a valid pose annotation'
                    )
                frame = str(entry.get('frame', 'map')).strip() or 'map'
                if frame != 'map':
                    raise NavigationClientError(
                        f'selected exhibit {exhibit_id} uses frame {frame!r}; only map is supported'
                    )
                label = str(entry.get('label') or exhibit_id)
                return exhibit_id, label, pose
            raise NavigationClientError(
                f'selected exhibit {exhibit_id} is not in the staged annotation list'
            )

        def _localize_worker() -> None:
            try:
                localization_client.trigger_localization()
                pose = localization_client.wait_for_pose(LOCALIZATION_TIMEOUT_SEC)
            except Exception as exc:
                _schedule_on_ui(lambda exc=exc: _set_localization_status(f'Robot pose: failed - {exc}'))
                _schedule_on_ui(_finish_localization)
                return
            _schedule_on_ui(lambda pose=pose: _apply_robot_pose(pose.x, pose.y, pose.yaw))
            _schedule_on_ui(_finish_localization)

        def _navigate_worker(exhibit_id: str, label: str, pose: ExhibitPose) -> None:
            cancel_event = self._navigation_cancel_event
            if cancel_event is None:
                _schedule_on_ui(
                    lambda: _set_navigation_status(
                        'Navigation: failed - internal cancel state was missing'
                    )
                )
                _schedule_on_ui(_finish_navigation)
                return
            try:
                try:
                    result = navigation_client.navigate_to_pose(
                        x=pose.x,
                        y=pose.y,
                        yaw=pose.yaw,
                        feedback_callback=lambda message: _schedule_on_ui(
                            lambda message=message: _set_navigation_status(message)
                        ),
                        cancel_event=cancel_event,
                    )
                except NavigationCanceledError:
                    _schedule_on_ui(
                        lambda: _set_navigation_status(
                            f'Navigation: canceled for {label} ({exhibit_id})'
                        )
                    )
                    return
                except Exception as exc:
                    _schedule_on_ui(
                        lambda exc=exc: _set_navigation_status(
                            f'Navigation: failed for {exhibit_id} - '
                            f'{_truncate_status_message(exc)}'
                        ),
                    )
                    return
                _schedule_on_ui(
                    lambda exhibit_id=exhibit_id, label=label, result=result: _set_navigation_status(
                        f'Navigation: {result.status} to {label} ({exhibit_id})'
                    ),
                )
            finally:
                _schedule_on_ui(_finish_navigation)

        def _on_locate_self() -> None:
            if self._localization_running:
                _set_localization_status('Robot pose: localization already running')
                return
            self._localization_running = True
            try:
                sidebar.set_localization_busy(True)
            except tk.TclError:
                pass
            _set_localization_status('Robot pose: localizing...')
            threading.Thread(target=_localize_worker, daemon=True).start()

        def _on_navigate_to_exhibit() -> None:
            if self._navigation_running:
                _set_navigation_status('Navigation: request already running')
                return
            try:
                exhibit_id, label, pose = _selected_exhibit_navigation_target()
            except Exception as exc:
                _set_navigation_status(f'Navigation: unavailable - {exc}')
                return
            self._navigation_running = True
            self._navigation_cancel_event = threading.Event()
            try:
                sidebar.set_navigation_busy(True)
            except tk.TclError:
                pass
            _set_navigation_status(
                f'Navigation: sending {label} ({exhibit_id}) at x={pose.x:.3f}, y={pose.y:.3f}'
            )
            threading.Thread(
                target=_navigate_worker,
                args=(exhibit_id, label, pose),
                daemon=True,
            ).start()

        def _on_cancel_navigation() -> None:
            if not self._navigation_running or self._navigation_cancel_event is None:
                _set_navigation_status('Navigation: no active request to cancel')
                return
            if self._navigation_cancel_event.is_set():
                _set_navigation_status('Navigation: cancel already requested...')
                return
            self._navigation_cancel_event.set()
            try:
                sidebar.set_navigation_cancel_enabled(False)
            except tk.TclError:
                pass
            _set_navigation_status('Navigation: cancel requested...')

        def _on_load_map(new_map_yaml_path: Path) -> None:
            _load_selected_map(new_map_yaml_path)

        sidebar._on_locate_self = _on_locate_self  # type: ignore[attr-defined]
        sidebar._on_navigate_to_exhibit = _on_navigate_to_exhibit  # type: ignore[attr-defined]
        sidebar._on_cancel_navigation = _on_cancel_navigation  # type: ignore[attr-defined]
        sidebar._on_load_map = _on_load_map  # type: ignore[attr-defined]

        region_tool = RegionTool(
            state=state,
            canvas=canvas,
            sidebar=sidebar,
            on_state_changed=_refresh,
        )
        pose_tool = PoseTool(
            state=state,
            canvas=canvas,
            sidebar=sidebar,
            on_state_changed=_refresh,
        )

        # The pose editor widget (yaw entry + Apply / Delete) is a
        # small LabelFrame that lives below the sidebar. It is built
        # lazily by ``get_pose_editor_widget`` and grid-attached here
        # so the operator can edit the yaw value of a staged pose
        # regardless of which canvas tool is currently active.
        pose_editor = pose_tool.get_pose_editor_widget(sidebar._scroll_parent())
        try:
            pose_editor.grid(
                row=6, column=0, columnspan=2, sticky="ew",
                padx=8, pady=(8, 8),
            )
        except tk.TclError:
            # Defensive: the sidebar's grid is internal; if a future
            # refactor changes the row count, fall back to pack so
            # the editor still appears somewhere visible.
            pose_editor.pack(fill="x", padx=8, pady=(8, 8))

        # ---- 10. Tool mode switching --------------------------------
        # The sidebar exposes a region / pose radio; only the
        # currently-selected tool should respond to canvas events.
        # We trace the underlying StringVar so a click on the radio
        # flips the activation immediately.
        def _apply_tool_mode(*_args: Any) -> None:
            mode = sidebar.get_tool_mode()
            try:
                if mode == "region":
                    pose_tool.deactivate()
                    region_tool.activate()
                elif mode == "pose":
                    region_tool.deactivate()
                    pose_tool.activate()
                else:
                    region_tool.deactivate()
                    pose_tool.deactivate()
            except tk.TclError:
                pass

        try:
            sidebar._tool_mode_var.trace_add("write", _apply_tool_mode)
        except (AttributeError, tk.TclError):
            # Older Tk versions or frozen interpreters may not
            # support trace_add; the launcher is still usable, the
            # operator just has to restart to switch tools.
            pass

        try:
            sidebar._exhibit_combobox.bind(
                "<<ComboboxSelected>>",
                lambda _event: _sync_pose_editor_from_selection(),
                add="+",
            )
        except (AttributeError, tk.TclError):
            pass

        # Initial activation. The sidebar's tool mode defaults to
        # "region" (the first entry in TOOL_MODES) so this is what
        # the operator sees on first launch.
        _apply_tool_mode()
        _sync_pose_editor_from_selection()

        # ---- 11. Window close protocol ------------------------------
        # AnnotationApp already installs its three-way "discard /
        # save / cancel" close handler; nothing to do here.

        # ---- 12. Stash references for diagnostics / teardown -------
        self._root: tk.Tk = root
        self._app: AnnotationApp = app
        self._state: AnnotationState = state
        self._bridge: WriteBridge = bridge
        self._localization_client = localization_client
        self._navigation_client = navigation_client
        self._canvas: AnnotationCanvas = canvas
        self._sidebar: Sidebar = sidebar
        self._region_tool: RegionTool = region_tool
        self._pose_tool: PoseTool = pose_tool

    # ------------------------------------------------------------------
    # Public surface
    # ------------------------------------------------------------------

    def run(self) -> int:
        """Start the Tk mainloop. Returns the process exit code."""
        self._root.mainloop()
        return 0

    def destroy(self) -> None:
        """Tear down the root window (best-effort).

        The launcher created the root (see ``__init__`` step 5) so
        it owns the lifecycle: tearing the root down here is what
        lets the test harness construct a second ``_Launcher``
        against a fresh Tk image pool, and it is what releases the
        X11 window when ``mainloop`` returns naturally.
        """
        if not self._owns_root:
            return
        try:
            self._root.destroy()
        except tk.TclError:
            # Interpreter is shutting down or the root is already
            # gone; nothing to do.
            pass


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def _show_startup_error(exc: BaseException) -> None:
    """Surface a startup error in a Tk dialog (or stderr if Tk is dead)."""
    message = f"{type(exc).__name__}: {exc}"
    try:
        holder = tk.Tk()
        holder.withdraw()
        try:
            messagebox.showerror("Museum Annotator - startup failed", message)
        finally:
            try:
                holder.destroy()
            except tk.TclError:
                pass
    except tk.TclError:
        print(
            "museum_annotator_gui: startup failed: " + message,
            file=sys.stderr,
        )


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Launch the museum annotator GUI.

    The function is the single public entry point exposed by the
    package:

    * the ``museum_annotator_gui`` console script (see ``setup.py``)
      calls :func:`main` with ``sys.argv[1:]``;
    * the :mod:`museum_pointing_selector_gui.__main__` shim calls
      :func:`main` with no arguments for ``python3 -m
      museum_pointing_selector_gui``.

    Returns the process exit code. ``0`` is success; non-zero is
    reserved for the documented failure modes (no ``DISPLAY``,
    missing input file, malformed data, ...).
    """
    if not os.environ.get("DISPLAY"):
        print(
            "museum_annotator_gui requires a graphical desktop. "
            "Run from the RDK X5 desktop, or use xvfb-run for headless smoke tests.",
            file=sys.stderr,
        )
        return 1

    args = _parse_argv(argv)
    try:
        launcher = _Launcher(
            semantic_map_path=args.semantic_map,
            schema_path=args.schema,
            map_yaml_path=args.map_yaml,
            map_pgm_path=args.map_pgm,
            title=TITLE,
            geometry=GEOMETRY,
            fullscreen=args.fullscreen,
        )
    except FileNotFoundError as exc:
        _show_startup_error(exc)
        return 1
    except (ValueError, yaml.YAMLError) as exc:
        # Catalog / map / semantic-map loaders raise ValueError for
        # shape problems; PyYAML raises YAMLError for parse problems.
        _show_startup_error(exc)
        return 1
    except tk.TclError as exc:
        _show_startup_error(exc)
        return 1

    try:
        return launcher.run()
    finally:
        launcher.destroy()


if __name__ == "__main__":
    raise SystemExit(main())
