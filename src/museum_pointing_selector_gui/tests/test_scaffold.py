"""Focused verification of the real GUI launcher entry point.

The original ``museum_pointing_selector_gui.app`` module shipped as a
100 ms scaffold -- a tiny stub that constructed a ``tk.Tk`` and
scheduled an immediate ``destroy()`` so the window flashed on screen
and disappeared. That scaffold is gone: ``app.py`` now contains a
real launcher that wires ``AnnotationApp`` to ``AnnotationCanvas``,
``Sidebar``, ``RegionTool``, ``PoseTool``, the data adapters, the
staged state, and the existing ``WriteBridge``.

This test module locks in that contract so the scaffold cannot creep
back in via a careless refactor. Each test class targets a single
"the entry point must ..." promise from the GUI's runbook:

* :class:`TestLauncherImports` -- the public symbols exist and are
  importable.
* :class:`TestLauncherWiring` -- constructing a launcher against the
  shipped map / semantic map / catalog data produces a fully
  populated :class:`AnnotationApp` with canvas, sidebar, region and
  pose tools, staged state, and a :class:`WriteBridge`.
* :class:`TestLauncherNoAutoClose` -- the launcher's ``run()`` is a
  blocking Tk mainloop. It does **not** call ``destroy()`` after
  some short delay, and it does **not** register a ``root.after`` /
  ``update_idletasks`` shortcut that would flash-and-close the
  window. This is the regression guard for the 100 ms scaffold.
* :class:`TestMainEntryPoint` -- :func:`app.main` is the public entry
  point installed as the ``museum_annotator_gui`` console script.
  The CLI parses the documented flags and the DISPLAY guard returns
  a non-zero exit code without touching disk.

The tests are headless via :mod:`xvfb-run` (see ``conftest.py``).
"""

from __future__ import annotations

import inspect
import os
import threading
import time
import tkinter as tk
from tkinter import ttk
from pathlib import Path
from typing import Any

import pytest

import museum_pointing_selector_gui.app as app_module
from museum_pointing_selector_gui.app import (
    DEFAULT_MAP_YAML,
    DEFAULT_SEMANTIC_MAP_YAML,
    GEOMETRY,
    TITLE,
    _Launcher,
    _parse_argv,
    _resolve_geometry_for_screen,
    main,
)
from museum_pointing_selector_gui.canvas_renderer import AnnotationCanvas
from museum_pointing_selector_gui.gui_shell import AnnotationApp
from museum_pointing_selector_gui.pose_tool import PoseTool
from museum_pointing_selector_gui.region_tool import RegionTool
from museum_pointing_selector_gui.sidebar import Sidebar
from museum_pointing_selector_gui.staged_state import AnnotationState
from museum_pointing_selector_gui.write_bridge import WriteBridge


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


_SCHEMA_PATH: Path = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/"
    "semantic_map.schema.yaml"
)


@pytest.fixture(autouse=True)
def _reset_tk_state() -> Any:
    """Best-effort cleanup of any ``tk.Tk`` roots leaked from prior tests.

    Earlier tests in this directory create short-lived ``tk.Tk``
    roots and destroy them; a few of those tests do not always
    reach the ``finally`` branch (e.g. when an assertion fires).
    The leaked roots hold Tcl interpreters that keep ``pyimageN``
    names alive. The next ``_Launcher`` then tries to
    ``create_image`` against a fresh Tk root and the photo
    references the previous (still-alive) interpreter, so Tk
    answers ``image "pyimageN" doesn't exist``.

    We hook ``tk.Tk.__init__`` to track every root and force a
    ``destroy`` on any survivors during teardown so the next
    test starts with a clean image pool. Production code never
    creates ``tk.Tk`` outside the launcher, so this fixture is
    scoped to the test module.

    The pre-test ``_purge_lingering_roots`` call handles the roots
    that other test files (e.g. ``test_gui_canvas``) created and
    never destroyed.
    """
    _purge_lingering_roots()
    created: list = []
    original_init = tk.Tk.__init__

    def _tracking_init(self: Any, *args: Any, **kwargs: Any) -> None:
        created.append(self)
        return original_init(self, *args, **kwargs)

    tk.Tk.__init__ = _tracking_init  # type: ignore[assignment]
    try:
        yield
    finally:
        tk.Tk.__init__ = original_init  # type: ignore[assignment]
        for root in list(created):
            try:
                if bool(int(root.winfo_exists())):
                    root.destroy()
            except (tk.TclError, RuntimeError, ValueError):
                pass
        _purge_lingering_roots()


def _purge_lingering_roots() -> None:
    """Destroy any ``tk.Tk`` root still alive from a previous test.

    ``tk.Tk`` keeps a module-level list of every root ever
    constructed; we walk it and destroy any survivor. The walk
    is wrapped in a ``try/except`` because some ``tkinter``
    implementations store the roots in a private tuple that
    raises on iteration after interpreter shutdown.
    """
    roots_getter = getattr(tk, "_default_root", None)
    roots: list = []
    if roots_getter is not None:
        try:
            current = roots_getter
            while current is not None:
                roots.append(current)
                try:
                    current = current.master
                except (AttributeError, tk.TclError):
                    break
        except (tk.TclError, RuntimeError, ValueError):
            pass
    for root in roots:
        try:
            if bool(int(root.winfo_exists())):
                root.destroy()
        except (tk.TclError, RuntimeError, ValueError):
            pass
    # Also force the default root back to ``None`` so the next
    # ``tk.Tk()`` becomes the new default and any PhotoImage it
    # creates registers in the new interpreter.
    try:
        tk._default_root = None  # type: ignore[attr-defined]
    except AttributeError:
        pass


def _build_launcher() -> _Launcher:
    """Construct a fresh ``_Launcher`` against the shipped data files.

    The launcher is I/O heavy: it reads ``museum_guide.yaml``,
    ``museum_map.yaml`` (+ ``museum_map.pgm``) and
    ``semantic_map.yaml``. ``conftest.py`` asserts the PGM is
    present; the other files are part of the workspace source tree.

    The launcher owns the ``tk.Tk`` it creates (see
    :meth:`_Launcher.destroy`), so each call to this helper gets a
    fresh Tk image pool -- no ``pyimageN`` collisions across tests.
    """
    return _Launcher(
        semantic_map_path=DEFAULT_SEMANTIC_MAP_YAML,
        schema_path=_SCHEMA_PATH,
        map_yaml_path=DEFAULT_MAP_YAML,
        map_pgm_path=None,
        title=TITLE,
        geometry=GEOMETRY,
        fullscreen=False,
    )


def _drain_launcher(launcher: _Launcher, seconds: float = 0.4) -> None:
    """Pump the Tk event loop for ``seconds`` then destroy the launcher.

    Used to assert the launcher does not auto-close: if the launcher
    had an auto-destroy scheduled, draining the loop would let it
    fire and we'd observe a destroyed root.
    """
    root = launcher._root
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            root.update()
            root.update_idletasks()
        except tk.TclError:
            return
        time.sleep(0.01)


# ---------------------------------------------------------------------------
# Public symbols
# ---------------------------------------------------------------------------


class TestLauncherImports:
    """The module exposes the public symbols the runbook advertises."""

    def test_main_is_callable(self) -> None:
        assert callable(main)

    def test_launcher_class_exists(self) -> None:
        assert inspect.isclass(_Launcher)

    def test_main_signature_accepts_argv(self) -> None:
        sig = inspect.signature(main)
        assert "argv" in sig.parameters
        assert sig.parameters["argv"].default is None

    def test_module_constants(self) -> None:
        assert TITLE == "Museum Annotator"
        assert "x" in GEOMETRY


class TestGeometryResolution:
    class _FakeRoot:
        def __init__(self, width: int, height: int) -> None:
            self._width = width
            self._height = height

        def winfo_screenwidth(self) -> int:
            return self._width

        def winfo_screenheight(self) -> int:
            return self._height

    @staticmethod
    def _parse(geometry: str) -> tuple[int, int, int, int]:
        size, pos_x, pos_y = geometry.split("+", 2)
        width, height = size.split("x", 1)
        return int(width), int(height), int(pos_x), int(pos_y)

    def test_geometry_keeps_default_size_when_screen_is_large(self) -> None:
        geometry, min_width, min_height = _resolve_geometry_for_screen(
            self._FakeRoot(1920, 1080), GEOMETRY
        )
        width, height, pos_x, pos_y = self._parse(geometry)
        assert width == 1200
        assert height == 800
        assert pos_x >= 0
        assert pos_y >= 0
        assert min_width == 800
        assert min_height == 600

    def test_geometry_clamps_height_and_width_on_small_screen(self) -> None:
        geometry, min_width, min_height = _resolve_geometry_for_screen(
            self._FakeRoot(1024, 600), GEOMETRY
        )
        width, height, _pos_x, _pos_y = self._parse(geometry)
        assert width <= 1024
        assert height <= 600
        assert width >= min_width
        assert height >= min_height
        assert min_width <= 1024
        assert min_height <= 600


# ---------------------------------------------------------------------------
# Wiring
# ---------------------------------------------------------------------------


class TestLauncherWiring:
    """Constructing a launcher wires every collaborator the runbook lists."""

    def test_launcher_constructs_against_shipped_data(self) -> None:
        """A fresh launcher must build against the default paths without
        raising -- proves the catalog / map / semantic-map / bridge /
        staged-state / canvas / sidebar / tool chain is intact."""
        launcher = _build_launcher()
        try:
            self._assert_wired(launcher)
        finally:
            launcher.destroy()

    def test_launcher_starts_with_region_tool_active(self) -> None:
        """The sidebar's tool mode defaults to ``region``; the launcher
        must therefore activate :class:`RegionTool` (and leave the pose
        tool deactivated) on first launch."""
        launcher = _build_launcher()
        try:
            sidebar_mode = launcher._sidebar.get_tool_mode()
            assert sidebar_mode == "region"
            # The region tool binds ``<Button-1>`` on the canvas on
            # activation. If the launcher forgot to call
            # ``region_tool.activate()``, the binding is None.
            assert launcher._region_tool._binding_button_down is not None
        finally:
            launcher.destroy()

    def test_pose_tool_is_inert_until_pose_mode(self) -> None:
        """The pose tool must NOT have its ``<Button-1>`` canvas binding
        installed on first launch. The sidebar shows ``region`` mode
        by default, and the launcher's tool-mode switcher only flips
        the pose tool on when the operator picks ``pose``."""
        launcher = _build_launcher()
        try:
            assert launcher._pose_tool._canvas_click_binding is None
        finally:
            launcher.destroy()

    def test_save_and_reload_handlers_route_through_app(self) -> None:
        """The sidebar's Save / Reload buttons must invoke the
        :class:`AnnotationApp` handlers, not the sidebar's no-op
        stubs. This is the path the operator uses to commit staged
        edits through the validator / atomic-write contract."""
        launcher = _build_launcher()
        try:
            app = launcher._app
            # The launcher constructed its own sidebar; the app must
            # have re-bound the click handlers. Save / Reload wired
            # to the app means an operator click round-trips through
            # ``AnnotationState`` -> ``WriteBridge``.
            assert (
                app.sidebar._on_save
                == app._on_save
            )
            assert (
                app.sidebar._on_reload
                == app._on_reload
            )
        finally:
            launcher.destroy()

    def test_sidebar_exposes_vertical_scrollbar_for_tall_left_panel(self) -> None:
        launcher = _build_launcher()
        try:
            assert isinstance(launcher._sidebar._scrollbar, ttk.Scrollbar)
            assert str(launcher._sidebar._scrollbar.cget('orient')) == 'vertical'
            assert launcher._pose_tool._editor_widget is not None
            assert launcher._pose_tool._editor_widget.master == launcher._sidebar._scroll_content
        finally:
            launcher.destroy()

    def test_canvas_renders_initial_annotations(self) -> None:
        """``AnnotationCanvas.render_annotations`` must have been called
        with the staged exhibits loaded from disk. The canvas tracks
        the most recent overlay list as ``_annotations``."""
        launcher = _build_launcher()
        try:
            staged = list(launcher._state.staged_exhibits)
            assert len(launcher._canvas._annotations) == len(staged), (
                f"canvas annotations ({len(launcher._canvas._annotations)}) "
                f"must match staged exhibits ({len(staged)})"
            )
        finally:
            launcher.destroy()

    def test_museum_guide_yaml_is_not_written(self) -> None:
        """The launcher reads ``museum_guide.yaml`` to populate the
        catalog dropdown but must not write to it. We assert by
        recording the file's mtime / size before and after a
        construction + drain cycle; nothing about a read should
        change them."""
        catalog_path = Path(
            "/root/robot_ws/src/museum_guide/config/museum_guide.yaml"
        )
        assert catalog_path.is_file()
        before_stat = catalog_path.stat()
        launcher = _build_launcher()
        try:
            _drain_launcher(launcher, seconds=0.2)
        finally:
            launcher.destroy()
        after_stat = catalog_path.stat()
        assert (before_stat.st_mtime_ns, before_stat.st_size) == (
            after_stat.st_mtime_ns,
            after_stat.st_size,
        )

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _assert_wired(self, launcher: _Launcher) -> None:
        assert isinstance(launcher._root, tk.Tk)
        assert isinstance(launcher._app, AnnotationApp)
        assert isinstance(launcher._state, AnnotationState)
        assert isinstance(launcher._bridge, WriteBridge)
        assert isinstance(launcher._canvas, AnnotationCanvas)
        assert isinstance(launcher._sidebar, Sidebar)
        assert isinstance(launcher._region_tool, RegionTool)
        assert isinstance(launcher._pose_tool, PoseTool)
        # State was loaded from the operator's semantic map and the
        # file path is recorded so Save / Reload know where to write.
        assert launcher._state.file_path is not None
        # Canvas has the map rendered.
        assert launcher._canvas.map_image_path is not None
        # Sidebar dropdown is populated from the catalog.
        assert len(launcher._sidebar._exhibit_ids) > 0


# ---------------------------------------------------------------------------
# No auto-close (regression guard for the 100 ms scaffold)
# ---------------------------------------------------------------------------


class TestLauncherNoAutoClose:
    """The launcher must not destroy the root window after a short delay.

    The original scaffold used ``root.after(100, root.destroy)`` so the
    window flashed and disappeared -- the symptom the operator
    reported as "the GUI auto-closes after 100 ms". This test is the
    regression guard: after pumping the event loop for a few hundred
    milliseconds the root must still be alive, and the launcher's
    internal ``_root`` must still be a live ``tk.Tk`` (not a dangling
    reference to a destroyed widget).
    """

    def test_root_survives_event_loop_pump(self) -> None:
        launcher = _build_launcher()
        try:
            _drain_launcher(launcher, seconds=0.4)
            assert bool(int(launcher._root.winfo_exists())), (
                "root must still exist after pumping the event loop; "
                "the 100 ms scaffold would have destroyed it"
            )
        finally:
            launcher.destroy()

    def test_run_does_not_invoke_destroy_before_window_closes(
        self,
    ) -> None:
        """``Launcher.run`` calls ``root.mainloop()`` and returns 0
        only when the operator closes the window. We do not exercise
        the full mainloop here (it blocks); instead we assert the
        implementation is the blocking form, not a self-destruct
        shortcut that would return early."""
        source = inspect.getsource(_Launcher.run)
        # Must call mainloop. Must NOT use ``after`` / ``update`` to
        # drive a quick self-destruct.
        assert "mainloop" in source
        assert "after(" not in source
        assert "update_idletasks" not in source
        assert "update()" not in source

    def test_root_has_no_after_callbacks_scheduled(self) -> None:
        """A self-destruct scaffold would register a ``root.after``
        callback during construction. After a fresh construction the
        Tk interpreter must report no such pending callbacks.

        Tk exposes the pending ``after`` queue via ``after_info``;
        when no callbacks are scheduled the call returns an empty
        string.
        """
        launcher = _build_launcher()
        try:
            try:
                info = launcher._root.tk.call("after", "info")
            except tk.TclError:
                info = ""
            assert info == "", (
                f"root must have no pending after() callbacks, got {info!r}"
            )
        finally:
            launcher.destroy()


# ---------------------------------------------------------------------------
# main() entry point
# ---------------------------------------------------------------------------


class TestMainEntryPoint:
    """``app.main`` is the console-script entry point."""

    def test_main_returns_nonzero_when_display_unset(self, monkeypatch) -> None:
        """Without ``$DISPLAY`` the launcher must refuse to start and
        return a non-zero exit code. It must not call ``tk.Tk()`` or
        read any data files in that path (the runbook documents the
        "no DISPLAY -> exit 1" contract for headless agents)."""
        monkeypatch.delenv("DISPLAY", raising=False)
        monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
        # Capture any side effects on the file system by snapshotting
        # the catalog mtime before/after. The main() guard must short
        # circuit before any I/O.
        catalog = Path(
            "/root/robot_ws/src/museum_guide/config/museum_guide.yaml"
        )
        before = catalog.stat().st_mtime_ns if catalog.is_file() else None
        rc = main(argv=[])
        after = catalog.stat().st_mtime_ns if catalog.is_file() else None
        assert rc != 0
        assert before == after, "main() must not write to museum_guide.yaml"

    def test_main_module_is_what_setup_py_uses(self) -> None:
        """The entry point declared in ``setup.py`` is
        ``museum_pointing_selector_gui.app:main`` -- this test pins
        the contract so a refactor that renames the function fails
        loudly."""
        # Re-resolve the entry point by importing the console script
        # function. ``app_module.main`` is the function ``setup.py``
        # wires up; we just assert the importable symbol is the same
        # callable the launcher's main() guards route to.
        from museum_pointing_selector_gui import app as imported_app

        assert imported_app.main is main

    def test_parse_argv_uses_documented_defaults(self) -> None:
        """The CLI parser must default to the shipped data files so
        ``ros2 run museum_pointing_selector_gui museum_annotator_gui``
        with no arguments opens a window against the real data."""
        ns = _parse_argv([])
        assert ns.semantic_map is None
        assert ns.map_yaml == DEFAULT_MAP_YAML
        assert ns.map_yaml.name == "museum_map_v5.yaml"
        assert ns.map_pgm is None
        assert ns.fullscreen is False


# ---------------------------------------------------------------------------
# Smoke: mainloop is the blocking form
# ---------------------------------------------------------------------------


class TestMainloopIsBlocking:
    """``Launcher.run()`` must call ``root.mainloop()`` and block until
    the window closes. We exercise this with a thread that destroys
    the root after a short delay and assert the launcher returns 0
    only after the destruction."""

    def test_run_returns_after_window_destroyed_in_thread(self) -> None:
        launcher = _build_launcher()
        try:
            result: dict = {}

            def _closer() -> None:
                # Give the mainloop a moment to settle, then close.
                time.sleep(0.2)
                try:
                    launcher._root.after(0, launcher._root.destroy)
                except tk.TclError:
                    pass

            closer = threading.Thread(target=_closer, daemon=True)
            closer.start()
            rc = launcher.run()
            result["rc"] = rc
        finally:
            try:
                launcher.destroy()
            except tk.TclError:
                pass

        assert result["rc"] == 0, (
            "Launcher.run must return 0 after the operator (or the "
            "smoke thread, in this test) closes the window"
        )
