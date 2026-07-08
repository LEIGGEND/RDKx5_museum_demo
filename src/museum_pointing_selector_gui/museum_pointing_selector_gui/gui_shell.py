"""Main GUI shell for the museum pointing selector annotator (Task 11).

This module wires the staged
:class:`~museum_pointing_selector_gui.staged_state.AnnotationState`,
the :class:`~museum_pointing_selector_gui.write_bridge.WriteBridge`,
and the :class:`~museum_pointing_selector_gui.sidebar.Sidebar` into a
single :class:`AnnotationApp` that owns the main ``tk.Tk`` window and
the operator-facing Save / Reload / close behaviour.

Public surface
--------------

* :class:`AnnotationApp` -- the main app. Owns the root ``tk.Tk``,
  the staged state, the save/reload bridge, the sidebar, and the
  dialog handlers.
* :class:`Dialogs` -- a swappable wrapper around
  ``tkinter.messagebox`` so headless tests can substitute mock
  dialogs without ever opening a real modal window.

Behaviour contract
------------------

* **Save** -- check :meth:`AnnotationState.has_conflict`, warn on
  conflict, then call :meth:`WriteBridge.save`. On success the
  sidebar dirty indicator flips to "Clean" and any previous error
  is cleared. On failure the validation errors land in the sidebar
  error label and a modal error dialog is shown.
* **Reload** -- when the state is dirty, confirm the discard with
  the operator; on confirm, call :meth:`WriteBridge.reload`. On
  success the sidebar dirty indicator flips to "Clean". On failure
  the error lands in the sidebar error label.
* **Close** -- three-way ``askyesnocancel`` prompt whenever the
  state is dirty. "Yes" discards staged edits and closes. "No"
  saves and then closes (only on a successful save). "Cancel"
  keeps the window open. When the state is clean, the window
  closes immediately.
* **Headless testability** -- :class:`AnnotationApp` does not call
  ``mainloop`` in its constructor. Tests construct the app, drive
  the save / reload / close handlers directly, and assert against
  the staged state and the sidebar indicators.

Boundary rules
--------------

* No filesystem or YAML parsing in this module. The
  :class:`WriteBridge` owns validation and atomic writes; this
  module only orchestrates the dialog flow and the sidebar
  updates.
* No canvas / tool / region / pose editing logic. The
  :class:`Sidebar` already owns the exhibit-id combobox, the
  tool-mode radios, and the Save/Reload buttons. This module
  rebinds those buttons to its own handlers.
"""

from __future__ import annotations

import tkinter as tk
from pathlib import Path
from tkinter import messagebox
from typing import Any, List, Optional

from .sidebar import Sidebar
from .staged_state import AnnotationState
from .write_bridge import WriteBridge


# ---------------------------------------------------------------------------
# Module constants
# ---------------------------------------------------------------------------


DEFAULT_TITLE: str = "Museum Annotator"
"""Default window title."""

DEFAULT_GEOMETRY: str = "960x640"
"""Default window geometry string."""

DEFAULT_SCHEMA_PATH: Path = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/"
    "semantic_map.schema.yaml"
)
"""Schema path used when the caller does not supply a ``bridge``."""


SIDEBAR_MIN_WIDTH: int = 240
"""Minimum width (in pixels) of the sidebar column."""


# ---------------------------------------------------------------------------
# Dialog wrapper
# ---------------------------------------------------------------------------


class Dialogs:
    """Swappable wrapper around ``tkinter.messagebox`` for tests.

    The default implementation forwards every call to the real
    ``tkinter.messagebox`` so a production deployment gets the
    standard modal dialogs. Tests subclass this and override the
    methods to record calls and inject scripted answers without
    ever opening a real window.

    The class is intentionally tiny -- a separate object per app
    instance so a test can inspect ``app.dialogs.calls`` after
    driving the save / reload / close flows.
    """

    def askyesno(self, title: str, message: str) -> bool:
        """Forward to :func:`tkinter.messagebox.askyesno`."""
        return bool(messagebox.askyesno(title, message))

    def askyesnocancel(self, title: str, message: str) -> Optional[bool]:
        """Forward to :func:`tkinter.messagebox.askyesnocancel`."""
        return messagebox.askyesnocancel(title, message)

    def showerror(self, title: str, message: str) -> None:
        """Forward to :func:`tkinter.messagebox.showerror`."""
        messagebox.showerror(title, message)

    def showwarning(self, title: str, message: str) -> None:
        """Forward to :func:`tkinter.messagebox.showwarning`."""
        messagebox.showwarning(title, message)


# ---------------------------------------------------------------------------
# Public class
# ---------------------------------------------------------------------------


class AnnotationApp:
    """The main museum-annotation app.

    The constructor builds the main ``tk.Tk`` (unless one is
    provided), constructs any missing collaborator, lays out the
    sidebar, and wires the window close protocol. It does **not**
    start ``mainloop`` -- call :meth:`run` for that. Tests drive
    the app through :meth:`_on_save`, :meth:`_on_reload`, and
    :meth:`_on_close` and assert on the staged state and the
    sidebar indicators.

    Parameters
    ----------
    root:
        ``tk.Tk`` window to use as the application root. If
        ``None`` (the default), a new ``tk.Tk`` is created and
        owned by this app (i.e. destroyed on :meth:`destroy`).
    state:
        The :class:`AnnotationState` tracking the loaded file
        and the staged edits. If ``None``, a new empty state is
        created. Tests typically supply a pre-loaded state to
        exercise the save / reload flows without going through
        the file dialog.
    bridge:
        The :class:`WriteBridge` for save / reload. If ``None``,
        a new one is created with ``schema_path``.
    sidebar:
        The :class:`Sidebar` to embed. If ``None``, a new sidebar
        is constructed and its Save / Reload buttons are bound
        to this app's handlers. If a sidebar is provided, its
        Save / Reload handlers are re-bound to this app so an
        existing sidebar still routes through the app.
    dialogs:
        :class:`Dialogs` instance for the confirm dialogs. If
        ``None``, a real :class:`Dialogs` is used. Tests pass a
        mock subclass to drive the flows without showing real
        dialogs.
    title:
        Window title. Defaults to :data:`DEFAULT_TITLE`.
    geometry:
        Initial geometry string. Defaults to
        :data:`DEFAULT_GEOMETRY`.
    schema_path:
        Schema path forwarded to :class:`WriteBridge` when no
        ``bridge`` is provided. Defaults to
        :data:`DEFAULT_SCHEMA_PATH`.
    """

    def __init__(
        self,
        root: Optional[tk.Tk] = None,
        state: Optional[AnnotationState] = None,
        bridge: Optional[WriteBridge] = None,
        sidebar: Optional[Sidebar] = None,
        dialogs: Optional[Dialogs] = None,
        title: str = DEFAULT_TITLE,
        geometry: str = DEFAULT_GEOMETRY,
        schema_path: Optional[Path] = None,
    ) -> None:
        self._owns_root: bool = root is None
        self.root: tk.Tk = root if root is not None else tk.Tk()

        self.state: AnnotationState = (
            state if state is not None else AnnotationState()
        )
        self.bridge: WriteBridge = (
            bridge
            if bridge is not None
            else WriteBridge(schema_path=schema_path or DEFAULT_SCHEMA_PATH)
        )
        self.dialogs: Dialogs = dialogs if dialogs is not None else Dialogs()

        # Sidebar construction. If the caller passes in their
        # own sidebar, re-bind its click handlers so Save / Reload
        # route through this app. The sidebar's docstring marks
        # those handlers as Task 11 hooks, so re-binding is the
        # documented wiring contract.
        if sidebar is None:
            self.sidebar: Sidebar = Sidebar(
                self.root,
                on_save=self._on_save,
                on_reload=self._on_reload,
            )
        else:
            self.sidebar = sidebar
            self.sidebar._on_save = self._on_save  # type: ignore[attr-defined]
            self.sidebar._on_reload = self._on_reload  # type: ignore[attr-defined]

        # Lay out the sidebar. The grid is explicit so the layout
        # is reproducible from tests and from any future canvas
        # view that shares the same root window.
        self.sidebar.grid(row=0, column=0, sticky="ns")
        self.root.columnconfigure(0, minsize=SIDEBAR_MIN_WIDTH)
        self.root.rowconfigure(0, weight=1)

        self.root.title(title)
        self.root.geometry(geometry)

        # Close protocol: forward the OS close button to our
        # three-way dirty-state prompt.
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # Initial sidebar status. With no file loaded the dirty
        # label is "Clean" and the error label is empty.
        self._refresh_sidebar()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def run(self) -> None:
        """Start the Tk mainloop. Tests typically do not call this."""
        self.root.mainloop()

    def destroy(self) -> None:
        """Destroy the root window if this app owns it.

        If the caller supplied their own ``root``, :meth:`destroy`
        is a no-op so the caller's lifecycle is preserved. This
        keeps the test ergonomics simple: tests that pass in their
        own ``root`` keep it alive across assertions.
        """
        if not self._owns_root:
            return
        try:
            self.root.destroy()
        except tk.TclError:
            # Already destroyed or interpreter is shutting down.
            pass

    # ------------------------------------------------------------------
    # Save
    # ------------------------------------------------------------------

    def _on_save(self) -> bool:
        """Save button handler. Returns True on a successful save.

        Routed to the sidebar's Save button. The actual flow lives
        in :meth:`_do_save`; this method exists so the sidebar's
        ``on_save`` callback has a stable public-ish target.
        """
        return self._do_save()

    def _do_save(self) -> bool:
        """Run the save flow. Returns True iff the file was written.

        Flow:

        1. If :attr:`AnnotationState.file_path` is ``None``, show
           an error dialog and return ``False``.
        2. If :meth:`AnnotationState.has_conflict` is ``True``,
           show a warning dialog describing the divergence. If the
           operator declines, abort and return ``False``.
        3. Call :meth:`WriteBridge.save`.
        4. On success: clear the sidebar error label, refresh the
           dirty indicator, return ``True``.
        5. On failure: write the validation errors to the sidebar
           error label and show a modal error dialog. Return
           ``False``.
        """
        if self.state.file_path is None:
            self.dialogs.showerror(
                "Save failed",
                "No file is loaded into the staged state.\n"
                "Open a semantic map before saving.",
            )
            return False

        if self.state.has_conflict():
            reason = self.state.get_conflict_reason() or (
                "the on-disk file changed since load"
            )
            proceed = self.dialogs.askyesno(
                "External change detected",
                "The semantic map on disk has been modified since "
                "this file was loaded:\n\n"
                f"  {reason}\n\n"
                "Saving will overwrite the external changes. "
                "Continue?",
            )
            if not proceed:
                return False

        result = self.bridge.save(self.state)
        if result.success:
            self.sidebar.set_error(None)
            self._refresh_sidebar()
            return True

        message = (
            "\n".join(result.errors)
            if result.errors
            else "save failed: unknown error"
        )
        self.sidebar.set_error(message)
        self.dialogs.showerror("Save failed", message)
        return False

    # ------------------------------------------------------------------
    # Reload
    # ------------------------------------------------------------------

    def _on_reload(self) -> bool:
        """Reload button handler. Returns True on a successful reload.

        Routed to the sidebar's Reload button. Flow:

        1. If :meth:`AnnotationState.is_dirty` is ``True``, show
           a "discard staged edits?" confirmation. If the operator
           declines, abort and return ``False``.
        2. Call :meth:`WriteBridge.reload`.
        3. On success: clear the sidebar error label, refresh the
           dirty indicator, return ``True``.
        4. On failure: write the error to the sidebar error label
           and show a modal error dialog. Return ``False``.
        """
        if self.state.is_dirty():
            proceed = self.dialogs.askyesno(
                "Discard staged edits?",
                "There are unsaved staged edits. Reloading from "
                "disk will discard them. Continue?",
            )
            if not proceed:
                return False

        result = self.bridge.reload(self.state)
        if result.success:
            self.sidebar.set_error(None)
            self._refresh_sidebar()
            return True

        message = (
            "\n".join(result.errors)
            if result.errors
            else "reload failed: unknown error"
        )
        self.sidebar.set_error(message)
        self.dialogs.showerror("Reload failed", message)
        return False

    # ------------------------------------------------------------------
    # Close
    # ------------------------------------------------------------------

    def _on_close(self) -> None:
        """Window close handler.

        Three-way ``askyesnocancel`` prompt whenever the state is
        dirty:

        * **Yes**    -- discard staged edits and close the window.
        * **No**     -- save first, then close on a successful save.
        * **Cancel** -- keep the window open.

        When the state is clean the window closes immediately.
        """
        if not self.state.is_dirty():
            self._do_close()
            return

        choice = self.dialogs.askyesnocancel(
            "Discard unsaved changes?",
            "There are unsaved staged edits.\n\n"
            "  Yes    -- discard and close\n"
            "  No     -- save and close\n"
            "  Cancel -- stay open",
        )
        if choice is None:
            # Cancel: keep the window open so the operator can
            # fix the edits and retry.
            return
        if choice is False:
            # No: try to save first. If save fails, keep the
            # window open so the operator can read the errors
            # off the sidebar and retry.
            if not self._do_save():
                return
        # Yes (discard) or save-OK: close.
        self._do_close()

    def _do_close(self) -> None:
        """Destroy the root window (if owned)."""
        try:
            self.root.destroy()
        except tk.TclError:
            pass

    # ------------------------------------------------------------------
    # Sidebar refresh
    # ------------------------------------------------------------------

    def _refresh_sidebar(self) -> None:
        """Push the current dirty / error state into the sidebar.

        Called after every state-mutating operation (save, reload,
        load, ...) so the dirty indicator always tracks the live
        :meth:`AnnotationState.is_dirty` result. The error label
        is cleared by the success branches of save / reload
        before this method is called.
        """
        if self.state.file_path is None:
            self.sidebar.set_dirty(False)
            return
        self.sidebar.set_dirty(self.state.is_dirty())


__all__ = [
    "AnnotationApp",
    "DEFAULT_GEOMETRY",
    "DEFAULT_SCHEMA_PATH",
    "DEFAULT_TITLE",
    "Dialogs",
    "SIDEBAR_MIN_WIDTH",
]
