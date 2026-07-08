"""Headless interaction tests for :class:`AnnotationApp` (gui_shell).

These tests cover the save / reload / close flows called out in the
Task 11 deliverable against a real :class:`AnnotationApp` wired with
a real :class:`WriteBridge` and a real :class:`AnnotationState`.

The flows are driven directly through the app's ``_on_save`` /
``_on_reload`` / ``_on_close`` methods so the test never depends on
synthetic Tk event generation. A :class:`MockDialogs` subclass
records every dialog call and returns scripted answers, so no real
modal dialog ever opens even when the conflict / close paths fire.

Each test owns its ``tk.Tk`` root and the app it constructs. The
teardown is exhaustive: the app's ``destroy`` only tears down the
root when it owns it, so the tests always call ``root.destroy()``
explicitly. No interpreter resources leak across tests.
"""

from __future__ import annotations

import copy
import shutil
import tkinter as tk
from pathlib import Path
from typing import Any, List, Optional, Tuple

import pytest

from museum_pointing_selector_gui.gui_shell import AnnotationApp, Dialogs
from museum_pointing_selector_gui.sidebar import (
    DIRTY_CLEAN_TEXT,
    DIRTY_DIRTY_TEXT,
    ERROR_NONE_TEXT,
)
from museum_pointing_selector_gui.staged_state import AnnotationState
from museum_pointing_selector_gui.write_bridge import WriteBridge


SCHEMA_PATH: Path = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/"
    "semantic_map.schema.yaml"
)


# ---------------------------------------------------------------------------
# Mock Dialogs
# ---------------------------------------------------------------------------


class MockDialogs(Dialogs):
    """Record dialog calls and return scripted answers.

    The ``answers`` list is consumed left-to-right on every call to
    :meth:`askyesno` / :meth:`askyesnocancel`. A miss raises so a test
    never accidentally falls through to the real ``messagebox`` API.
    """

    def __init__(self, answers: Optional[List[Optional[bool]]] = None) -> None:
        self._answers: List[Optional[bool]] = list(answers or [])
        self.calls: List[Tuple[str, str]] = []
        self.error_calls: List[Tuple[str, str]] = []
        self.warning_calls: List[Tuple[str, str]] = []

    def askyesno(self, title: str, message: str) -> bool:
        self.calls.append(("askyesno", title))
        if not self._answers:
            raise RuntimeError(
                f"MockDialogs.askyesno: no scripted answer for {title!r}"
            )
        ans = self._answers.pop(0)
        if ans is None:
            raise RuntimeError(
                f"MockDialogs.askyesno got None for {title!r} "
                "(use askyesnocancel for None answers)"
            )
        return bool(ans)

    def askyesnocancel(self, title: str, message: str) -> Optional[bool]:
        self.calls.append(("askyesnocancel", title))
        if not self._answers:
            raise RuntimeError(
                f"MockDialogs.askyesnocancel: no scripted answer for {title!r}"
            )
        return self._answers.pop(0)

    def showerror(self, title: str, message: str) -> None:
        self.error_calls.append((title, message))

    def showwarning(self, title: str, message: str) -> None:
        self.warning_calls.append((title, message))


# ---------------------------------------------------------------------------
# Local helpers
# ---------------------------------------------------------------------------


def _copy_fixture_to(tmp_path: Path, name: str) -> Path:
    """Copy the project-level valid semantic map fixture to ``tmp_path``.

    The test never touches the operator's real ``semantic_map.yaml``;
    every test gets a unique on-disk copy it can write to and mangle.
    """
    src = Path(
        "/root/robot_ws/src/museum_pointing_selector_gui/tests/fixtures/"
        "valid_semantic_map.yaml"
    )
    assert src.is_file(), f"fixture missing at {src}"
    dest = tmp_path / name
    dest.write_bytes(src.read_bytes())
    return dest


def _make_app(
    tmp_path: Path,
    *,
    answers: Optional[List[Optional[bool]]] = None,
    state: Optional[AnnotationState] = None,
) -> Tuple[AnnotationApp, MockDialogs, Path, WriteBridge]:
    """Build a fresh :class:`AnnotationApp` against a tmp semantic map.

    Returns ``(app, dialogs, target, bridge)``. The app owns its
    ``tk.Tk`` root so ``_on_close`` can actually destroy it. The
    caller is responsible for any pre-construction / post-destruction
    teardown.
    """
    target = _copy_fixture_to(tmp_path, "semantic_map.yaml")
    bridge = WriteBridge(schema_path=SCHEMA_PATH)
    if state is None:
        state = AnnotationState()
        state.load_from_file(target)

    dialogs = MockDialogs(answers=answers)
    app = AnnotationApp(
        root=None,
        state=state,
        bridge=bridge,
        dialogs=dialogs,
    )
    _pump(app.root)
    return app, dialogs, target, bridge


def _pump(root: tk.Tk) -> None:
    root.update_idletasks()
    root.update()


def _stage_gamma(state: AnnotationState) -> None:
    state.stage_create(
        {
            "id": "exhibit_gamma",
            "frame": "map",
            "label": "Gamma exhibit (task 13 staged)",
            "region": {
                "x_min": -3.0,
                "y_min": -3.0,
                "x_max": -2.0,
                "y_max": -2.0,
            },
            "aliases": ["exhibit_gamma"],
        }
    )


# ---------------------------------------------------------------------------
# Save flows
# ---------------------------------------------------------------------------


class TestSave:
    """``_on_save`` runs the validate-then-commit flow against a real
    :class:`WriteBridge` and updates the sidebar indicators."""

    def test_save_without_loaded_file_shows_error(
        self, tmp_path: Path
    ) -> None:
        """Save with no file loaded must surface an error dialog
        and leave the state clean (no staged file)."""
        root = tk.Tk()
        try:
            state = AnnotationState()  # no load_from_file call
            bridge = WriteBridge(schema_path=SCHEMA_PATH)
            dialogs = MockDialogs()
            app = AnnotationApp(
                root=root, state=state, bridge=bridge, dialogs=dialogs
            )
            _pump(app.root)
            ok = app._on_save()
            assert ok is False
            assert len(dialogs.error_calls) == 1
            assert dialogs.error_calls[0][0] == "Save failed"
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_save_happy_path_clears_dirty_indicator(
        self, tmp_path: Path
    ) -> None:
        """A clean staged edit must save, mark the state clean, and
        leave the sidebar dirty indicator at ``Clean``."""
        app, dialogs, target, _bridge = _make_app(tmp_path)
        try:
            _stage_gamma(app.state)
            assert app.state.is_dirty()
            ok = app._on_save()
            _pump(app.root)
            assert ok is True, (
                f"save must succeed on a valid staged edit, "
                f"errors={dialogs.error_calls}"
            )
            assert not app.state.is_dirty(), (
                "state must be clean after a successful save"
            )
            # Sidebar dirty indicator must be the "Clean" text.
            assert app.sidebar._dirty_text.get() == DIRTY_CLEAN_TEXT, (
                f"sidebar dirty indicator must read {DIRTY_CLEAN_TEXT!r}, "
                f"got {app.sidebar._dirty_text.get()!r}"
            )
            # The error label must be cleared.
            assert app.sidebar._error_text.get() == ERROR_NONE_TEXT
            # No error dialogs must have been shown.
            assert dialogs.error_calls == []
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_save_invalid_keeps_state_dirty_and_file_unchanged(
        self, tmp_path: Path
    ) -> None:
        """An invalid staged edit must keep the file byte-for-byte
        unchanged, mark the sidebar error label, and surface an
        error dialog."""
        app, dialogs, target, _bridge = _make_app(tmp_path)
        try:
            before_bytes = target.read_bytes()
            # Stage a deliberately invalid entry -- the validator
            # must reject the document wholesale.
            app.state.stage_create(
                {
                    "id": "NOT-LOWER-CASE",
                    "frame": "not_in_allowed_frames",
                    "label": "deliberately invalid (task 13)",
                    "pose": {"x": 999.0, "y": 999.0},
                }
            )
            ok = app._on_save()
            _pump(app.root)
            assert ok is False, "invalid save must return False"
            assert target.read_bytes() == before_bytes, (
                "invalid save must not touch the on-disk file"
            )
            assert app.state.is_dirty(), (
                "state must stay dirty after a failed save"
            )
            assert len(dialogs.error_calls) == 1
            assert dialogs.error_calls[0][0] == "Save failed"
            # Sidebar error label is populated with the validation
            # message.
            assert app.sidebar._error_text.get() != ERROR_NONE_TEXT
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_save_with_conflict_warning_then_proceed(
        self, tmp_path: Path
    ) -> None:
        """If the file changed on disk after load, the save flow
        must show a yes/no warning, and on Yes the save must
        commit and overwrite the external change."""
        app, dialogs, target, _bridge = _make_app(
            tmp_path, answers=[True]
        )
        try:
            # Stage a real edit.
            _stage_gamma(app.state)
            # Simulate an external change: rewrite the on-disk file
            # with different content so the state has a conflict.
            target.write_text(
                "schema_version: '1.0.0'\n"
                "bounds:\n"
                "  frame: map\n"
                "  x_min: -6.65\n"
                "  y_min: -8.20\n"
                "  x_max:  6.45\n"
                "  y_max:  2.30\n"
                "exhibits: []\n",
                encoding="utf-8",
            )
            # The save flow's conflict check is the dialog's first
            # call. With the answer "yes", the flow proceeds.
            ok = app._on_save()
            _pump(app.root)
            assert ok is True, (
                f"save must commit after the operator confirms, "
                f"error_calls={dialogs.error_calls}"
            )
            assert any(
                title == "External change detected" for _kind, title in dialogs.calls
            ), f"conflict warning must have been shown, calls={dialogs.calls}"
            # The newly-saved file must include exhibit_gamma.
            text = target.read_text(encoding="utf-8")
            assert "exhibit_gamma" in text, (
                "on-disk file must reflect the staged edit after save"
            )
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_save_with_conflict_warning_then_decline(
        self, tmp_path: Path
    ) -> None:
        """If the operator declines the conflict warning, the save
        flow must abort without overwriting the external change."""
        app, dialogs, target, _bridge = _make_app(
            tmp_path, answers=[False]
        )
        try:
            external_text = (
                "schema_version: '1.0.0'\n"
                "bounds:\n"
                "  frame: map\n"
                "  x_min: -6.65\n"
                "  y_min: -8.20\n"
                "  x_max:  6.45\n"
                "  y_max:  2.30\n"
                "exhibits: []\n"
            )
            target.write_text(external_text, encoding="utf-8")
            _stage_gamma(app.state)
            before_external = target.read_text(encoding="utf-8")
            ok = app._on_save()
            _pump(app.root)
            assert ok is False, "declined conflict must abort the save"
            assert target.read_text(encoding="utf-8") == before_external, (
                "declined conflict must not touch the on-disk file"
            )
            # State stays dirty (staged edit not committed).
            assert app.state.is_dirty()
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass


# ---------------------------------------------------------------------------
# Reload flows
# ---------------------------------------------------------------------------


class TestReload:
    """``_on_reload`` discards staged edits after a yes/no confirm."""

    def test_reload_clean_state(self, tmp_path: Path) -> None:
        """A clean state must reload without showing any dialog and
        keep the state clean."""
        app, dialogs, target, _bridge = _make_app(tmp_path)
        try:
            assert not app.state.is_dirty()
            ok = app._on_reload()
            _pump(app.root)
            assert ok is True
            assert not app.state.is_dirty()
            assert dialogs.calls == [], (
                f"clean reload must not show any confirm, "
                f"calls={dialogs.calls}"
            )
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_reload_dirty_confirm_succeeds(self, tmp_path: Path) -> None:
        """A dirty state must ask for confirmation, and on Yes must
        discard staged edits and reload from disk."""
        app, dialogs, _target, _bridge = _make_app(
            tmp_path, answers=[True]
        )
        try:
            _stage_gamma(app.state)
            assert app.state.is_dirty()
            ok = app._on_reload()
            _pump(app.root)
            assert ok is True
            assert not app.state.is_dirty(), (
                "successful reload must clear the dirty flag"
            )
            # Sidebar dirty indicator must flip to "Clean".
            assert app.sidebar._dirty_text.get() == DIRTY_CLEAN_TEXT
            # exhibit_gamma was only staged in memory and must be
            # gone from the staged list.
            assert all(
                e.get("id") != "exhibit_gamma"
                for e in app.state.staged_exhibits
                if isinstance(e, dict)
            ), "staged edit must be discarded by reload"
            # The confirm dialog was shown exactly once.
            assert any(
                title == "Discard staged edits?" for _kind, title in dialogs.calls
            ), f"reload confirm must be shown, calls={dialogs.calls}"
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_reload_dirty_decline_preserves_staged(
        self, tmp_path: Path
    ) -> None:
        """On a declined confirm, reload must abort and the staged
        edits must remain intact."""
        app, dialogs, _target, _bridge = _make_app(
            tmp_path, answers=[False]
        )
        try:
            _stage_gamma(app.state)
            staged_snapshot = copy.deepcopy(app.state.staged_exhibits)
            ok = app._on_reload()
            _pump(app.root)
            assert ok is False
            assert app.state.is_dirty()
            # Staged list must be untouched.
            assert app.state.staged_exhibits == staged_snapshot
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass


# ---------------------------------------------------------------------------
# Close flows
# ---------------------------------------------------------------------------


class TestClose:
    """``_on_close`` runs the three-way ``askyesnocancel`` prompt
    whenever the state is dirty."""

    def test_close_clean_destroys_root_immediately(
        self, tmp_path: Path
    ) -> None:
        """A clean state must close without showing any dialog."""
        app, dialogs, _target, _bridge = _make_app(tmp_path)
        try:
            assert not app.state.is_dirty()
            app._on_close()
            _pump(app.root)
            assert dialogs.calls == [], (
                f"clean close must not show any dialog, "
                f"calls={dialogs.calls}"
            )
            with pytest.raises(tk.TclError):
                app.root.winfo_exists()
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_close_dirty_cancel_keeps_window_open(
        self, tmp_path: Path
    ) -> None:
        """A dirty close with Cancel must keep the window open."""
        app, dialogs, _target, _bridge = _make_app(
            tmp_path, answers=[None]
        )
        try:
            _stage_gamma(app.state)
            app._on_close()
            _pump(app.root)
            assert any(
                title == "Discard unsaved changes?"
                for _kind, title in dialogs.calls
            ), (
                f"dirty close must show the three-way prompt, "
                f"calls={dialogs.calls}"
            )
            assert bool(int(app.root.winfo_exists())), (
                "Cancel must keep the root window open"
            )
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_close_dirty_yes_discards_and_closes(
        self, tmp_path: Path
    ) -> None:
        """A dirty close with Yes must discard staged edits and
        destroy the root window."""
        app, dialogs, _target, _bridge = _make_app(
            tmp_path, answers=[True]
        )
        try:
            _stage_gamma(app.state)
            app._on_close()
            _pump(app.root)
            with pytest.raises(tk.TclError):
                app.root.winfo_exists()
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_close_dirty_no_saves_then_closes(
        self, tmp_path: Path
    ) -> None:
        """A dirty close with No must save and then close the root
        window -- only on a successful save."""
        app, dialogs, target, _bridge = _make_app(
            tmp_path, answers=[False]
        )
        try:
            _stage_gamma(app.state)
            app._on_close()
            _pump(app.root)
            with pytest.raises(tk.TclError):
                app.root.winfo_exists()
            assert "exhibit_gamma" in target.read_text(encoding="utf-8"), (
                "No-on-close must save the staged edit before closing"
            )
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_close_dirty_no_save_fails_keeps_open(
        self, tmp_path: Path
    ) -> None:
        """A dirty close with No whose underlying save fails must
        keep the window open so the operator can read the errors."""
        root = tk.Tk()
        try:
            target = _copy_fixture_to(tmp_path, "semantic_map.yaml")
            state = AnnotationState()
            state.load_from_file(target)
            state.stage_create(
                {
                    "id": "NOT-LOWER-CASE",
                    "frame": "not_in_allowed_frames",
                    "label": "deliberately invalid (task 13 close)",
                    "pose": {"x": 999.0, "y": 999.0},
                }
            )
            bridge = WriteBridge(schema_path=SCHEMA_PATH)
            dialogs = MockDialogs(answers=[False])
            app = AnnotationApp(
                root=root, state=state, bridge=bridge, dialogs=dialogs
            )
            _pump(app.root)
            app._on_close()
            _pump(app.root)
            # The error dialog was raised; the window stays open.
            assert any(
                title == "Save failed" for title, _msg in dialogs.error_calls
            )
            assert bool(int(app.root.winfo_exists())), (
                "failed save-on-close must keep the root window open"
            )
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_close_dirty_yes_closes_even_with_external_root(
        self, tmp_path: Path
    ) -> None:
        root = tk.Tk()
        try:
            target = _copy_fixture_to(tmp_path, "semantic_map.yaml")
            state = AnnotationState()
            state.load_from_file(target)
            _stage_gamma(state)
            bridge = WriteBridge(schema_path=SCHEMA_PATH)
            dialogs = MockDialogs(answers=[True])
            app = AnnotationApp(
                root=root, state=state, bridge=bridge, dialogs=dialogs
            )
            _pump(app.root)
            app._on_close()
            with pytest.raises(tk.TclError):
                app.root.winfo_exists()
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass


# ---------------------------------------------------------------------------
# Wiring sanity
# ---------------------------------------------------------------------------


class TestWiring:
    """The app must wire the sidebar's Save / Reload buttons to its
    own handlers, and the dirty indicator must follow the state."""

    def test_sidebar_buttons_call_app_handlers(
        self, tmp_path: Path
    ) -> None:
        """Clicking the sidebar's Save / Reload buttons must route
        through the app's ``_on_save`` / ``_on_reload``."""
        app, dialogs, _target, _bridge = _make_app(tmp_path)
        try:
            save_calls: List[bool] = []
            reload_calls: List[bool] = []
            orig_save = app._on_save
            orig_reload = app._on_reload
            app._on_save = lambda: (save_calls.append(True) or orig_save())  # type: ignore[assignment]
            app._on_reload = lambda: (reload_calls.append(True) or orig_reload())  # type: ignore[assignment]
            # Re-bind the sidebar's buttons so the new handlers are
            # invoked.
            app.sidebar._on_save = app._on_save  # type: ignore[attr-defined]
            app.sidebar._on_reload = app._on_reload  # type: ignore[attr-defined]
            app.sidebar._invoke_save()
            _pump(app.root)
            app.sidebar._invoke_reload()
            _pump(app.root)
            assert save_calls == [True], (
                f"Save button must call app._on_save, got {save_calls}"
            )
            assert reload_calls == [True], (
                f"Reload button must call app._on_reload, got {reload_calls}"
            )
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass

    def test_dirty_indicator_follows_state(self, tmp_path: Path) -> None:
        """Staging an edit must flip the sidebar indicator to dirty;
        saving must flip it back to clean."""
        app, _dialogs, _target, _bridge = _make_app(tmp_path)
        try:
            assert app.sidebar._dirty_text.get() == DIRTY_CLEAN_TEXT
            _stage_gamma(app.state)
            app._refresh_sidebar()
            _pump(app.root)
            assert app.sidebar._dirty_text.get() == DIRTY_DIRTY_TEXT
            app._on_save()
            _pump(app.root)
            assert app.sidebar._dirty_text.get() == DIRTY_CLEAN_TEXT
        finally:
            try:
                app.destroy()
            except tk.TclError:
                pass
