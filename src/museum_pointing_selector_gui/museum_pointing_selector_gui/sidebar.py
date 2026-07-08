"""Sidebar control surface for the museum pointing selector GUI.

The :class:`Sidebar` is a ``tk.Frame``-based control panel that owns
the operator-facing entry points which are not part of the canvas
itself:

* an *exhibit ID selector* (a ``ttk.Combobox`` in ``readonly`` mode,
  populated from a :class:`~museum_pointing_selector_gui.data_adapters.Catalog`
  so the operator can never type or pick an unknown ID);
* a *tool mode switcher* (two ``ttk.Radiobutton`` widgets for
  ``region`` and ``pose`` mode);
* *status indicators* for the current dirty and error state;
* *Save* and *Reload* action buttons whose click handlers are wired
  as no-op stubs (Task 11 replaces them with the real validator and
  atomic-write glue).

The sidebar is intentionally decoupled from ``staged_state`` and
``write_bridge``; it reads from the catalog and exposes the current
selection through :meth:`get_selected_exhibit_id` and
:meth:`get_tool_mode`. The rest of the GUI pulls those values and
mutates the staged state elsewhere.

Boundary rules
--------------

* No filesystem access. Catalog lookup goes through
  :func:`museum_pointing_selector_gui.data_adapters.is_known_exhibit_id`
  (Task 3) and the
  :class:`~museum_pointing_selector_gui.data_adapters.Catalog` instance
  passed to :meth:`refresh_exhibit_list`.
* No save logic. The Save/Reload buttons are stubs that may be
  re-bound by :class:`gui_shell` after the sidebar is constructed;
  Task 11 swaps the stubs for real handlers.
* No exhibit content editing lives in this module. The sidebar only
  selects *which* exhibit is active; the editor surface for a given
  exhibit is owned by ``canvas_view`` / ``region_tool`` / ``pose_tool``.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, List, Optional, Sequence, Tuple

import tkinter as tk
from tkinter import ttk

from .data_adapters import Catalog, is_known_exhibit_id


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------


TOOL_MODES: Tuple[str, ...] = ("region", "pose")
"""Tuple of supported tool mode values, in display order."""

# Tool mode display labels. The radiobutton ``value`` stays the
# lowercase string from :data:`TOOL_MODES` so ``get_tool_mode()`` can
# return a stable, machine-friendly value regardless of locale.
TOOL_MODE_LABELS: dict = {
    "region": "Region",
    "pose": "Pose",
}

MAP_UNKNOWN_TEXT: str = "Map: unknown"

# Indicator text constants. Keeping them module-level makes the
# "no error" / "clean" strings easy to find and override from tests.
ERROR_NONE_TEXT: str = ""
DIRTY_CLEAN_TEXT: str = "Clean"
DIRTY_DIRTY_TEXT: str = "Unsaved changes"
CURSOR_UNKNOWN_TEXT: str = "Cursor: outside map"
LOCALIZATION_IDLE_TEXT: str = "Robot pose: unavailable"
NAVIGATION_IDLE_TEXT: str = "Navigation: idle"


# ---------------------------------------------------------------------------
# Public class
# ---------------------------------------------------------------------------


class Sidebar(tk.Frame):
    """Sidebar control surface for the museum pointing selector GUI.

    The sidebar is constructed as a child of an existing ``tk`` widget
    (typically the main window or a container ``tk.Frame``). It does
    **not** own ``tk.Tk`` and does **not** start ``mainloop``; the
    caller is responsible for the root window lifecycle.

    Parameters
    ----------
    parent:
        Parent ``tk`` widget.
    catalog:
        Optional pre-loaded :class:`Catalog`. When ``None`` the
        sidebar starts with an empty dropdown and the caller is
        expected to call :meth:`refresh_exhibit_list` once the
        catalog is available.
    on_save / on_reload:
        Optional callables invoked when the operator clicks the
        Save / Reload buttons. Both default to no-op stubs - the
        GUI shell re-binds them in Task 11.
    on_locate_self / on_navigate_to_exhibit / on_cancel_navigation:
        Optional callables invoked by the operator-side localization
        and navigation controls.
    **kwargs:
        Forwarded to :class:`tk.Frame`.

    Notes
    -----
    The exhibit-ID combobox is built with ``state="readonly"`` and
    its value list is regenerated from the catalog on
    :meth:`refresh_exhibit_list`. The combobox exposes no edit field
    for free text; the only writable widget for the exhibit ID is
    the operator's selection from the dropdown.

    The visible sidebar area is scrollable. The operator can drag the
    vertical scrollbar when the stacked controls (status, navigation,
    pose editor, future sections) exceed the current window height.
    """

    def __init__(
        self,
        parent: tk.Misc,
        catalog: Optional[Catalog] = None,
        on_save: Optional[Any] = None,
        on_reload: Optional[Any] = None,
        available_maps: Optional[Sequence[tuple[str, Path]]] = None,
        on_load_map: Optional[Any] = None,
        on_locate_self: Optional[Any] = None,
        on_navigate_to_exhibit: Optional[Any] = None,
        on_cancel_navigation: Optional[Any] = None,
        **kwargs: Any,
    ) -> None:
        super().__init__(parent, **kwargs)

        self._catalog: Optional[Catalog] = catalog
        self._on_save = on_save if on_save is not None else self._default_save
        self._on_reload = on_reload if on_reload is not None else self._default_reload
        self._on_load_map = on_load_map if on_load_map is not None else self._default_load_map
        self._on_locate_self = (
            on_locate_self if on_locate_self is not None else self._default_locate_self
        )
        self._on_navigate_to_exhibit = (
            on_navigate_to_exhibit
            if on_navigate_to_exhibit is not None
            else self._default_navigate_to_exhibit
        )
        self._on_cancel_navigation = (
            on_cancel_navigation
            if on_cancel_navigation is not None
            else self._default_cancel_navigation
        )

        self._exhibit_ids: List[str] = []
        self._current_exhibit_id: str = ""
        self._available_maps: List[tuple[str, Path]] = []

        self._tool_mode_var = tk.StringVar(value=TOOL_MODES[0])
        self._map_var = tk.StringVar(value="")
        self._dirty_text = tk.StringVar(value=DIRTY_CLEAN_TEXT)
        self._error_text = tk.StringVar(value=ERROR_NONE_TEXT)
        self._cursor_text = tk.StringVar(value=CURSOR_UNKNOWN_TEXT)
        self._map_text = tk.StringVar(value=MAP_UNKNOWN_TEXT)
        self._localization_text = tk.StringVar(value=LOCALIZATION_IDLE_TEXT)
        self._navigation_text = tk.StringVar(value=NAVIGATION_IDLE_TEXT)

        self._scroll_canvas: Optional[tk.Canvas] = None
        self._scroll_content: Optional[tk.Frame] = None
        self._scroll_window_id: Optional[int] = None
        self._scrollbar: Optional[ttk.Scrollbar] = None
        self._mousewheel_bound: bool = False

        self._build_scroll_shell()

        self._build_widgets()
        self.set_navigation_busy(False)

        if catalog is not None:
            self.refresh_exhibit_list(catalog)
        if available_maps is not None:
            self.set_available_maps(available_maps)

        self.set_dirty(False)
        self.set_error(None)

    # ------------------------------------------------------------------
    # Widget construction
    # ------------------------------------------------------------------

    def _build_scroll_shell(self) -> None:
        canvas = tk.Canvas(
            self,
            highlightthickness=0,
            borderwidth=0,
        )
        scrollbar = ttk.Scrollbar(self, orient="vertical", command=canvas.yview)
        content = ttk.Frame(canvas)
        window_id = canvas.create_window((0, 0), window=content, anchor="nw")

        self._scroll_canvas = canvas
        self._scroll_content = content
        self._scroll_window_id = window_id
        self._scrollbar = scrollbar

        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.grid(row=0, column=0, sticky="nsew")
        scrollbar.grid(row=0, column=1, sticky="ns")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)

        content.bind("<Configure>", self._update_scroll_region, add="+")
        canvas.bind("<Configure>", self._update_scroll_region, add="+")

        for widget in (self, canvas, content):
            widget.bind("<Enter>", self._bind_mousewheel, add="+")
            widget.bind("<Leave>", self._unbind_mousewheel, add="+")

    def _widget_parent(self) -> tk.Misc:
        return self._scroll_content if self._scroll_content is not None else self

    def _build_widgets(self) -> None:
        """Lay out the sidebar widgets.

        The layout is intentionally explicit (no ``pack(fill='both',
        expand=True)``) so the sidebar sits at a fixed width in the
        main window. Tests rely on the widget hierarchy being stable.
        """
        parent = self._widget_parent()

        title = ttk.Label(parent, text="Exhibit / Tool", font=("TkDefaultFont", 11, "bold"))
        title.grid(row=0, column=0, columnspan=2, sticky="w", padx=8, pady=(8, 4))

        exhibit_label = ttk.Label(parent, text="Exhibit ID")
        exhibit_label.grid(row=1, column=0, sticky="w", padx=8, pady=(4, 0))

        self._exhibit_combobox = ttk.Combobox(
            parent,
            values=[],
            state="readonly",
            exportselection=False,
        )
        self._exhibit_combobox.grid(
            row=1, column=1, sticky="ew", padx=8, pady=(4, 0)
        )
        self._exhibit_combobox.bind("<<ComboboxSelected>>", self._on_exhibit_changed)

        tool_label = ttk.Label(parent, text="Tool mode")
        tool_label.grid(row=2, column=0, sticky="w", padx=8, pady=(8, 0))

        tool_frame = ttk.Frame(parent)
        tool_frame.grid(row=2, column=1, sticky="w", padx=8, pady=(8, 0))

        self._tool_radiobuttons = {}
        for index, mode in enumerate(TOOL_MODES):
            radio = ttk.Radiobutton(
                tool_frame,
                text=TOOL_MODE_LABELS.get(mode, mode),
                value=mode,
                variable=self._tool_mode_var,
            )
            radio.grid(row=0, column=index, padx=(0, 8), sticky="w")
            self._tool_radiobuttons[mode] = radio

        map_frame = ttk.LabelFrame(parent, text="Map")
        map_frame.grid(
            row=3, column=0, columnspan=2, sticky="ew", padx=8, pady=(12, 4)
        )
        self._map_combobox = ttk.Combobox(
            map_frame,
            values=[],
            state="readonly",
            exportselection=False,
            textvariable=self._map_var,
        )
        self._map_combobox.grid(row=0, column=0, sticky="ew", padx=6, pady=(6, 4))
        self._load_map_button = ttk.Button(
            map_frame,
            text="Load Map",
            command=self._invoke_load_map,
        )
        self._load_map_button.grid(row=0, column=1, sticky="ew", padx=6, pady=(6, 4))
        self._map_label = ttk.Label(
            map_frame,
            textvariable=self._map_text,
            wraplength=220,
            justify='left',
        )
        self._map_label.grid(row=1, column=0, columnspan=2, sticky="we", padx=6, pady=(0, 4))
        map_frame.columnconfigure(0, weight=1)

        # Status indicators. The dirty label switches between "Clean"
        # and "Unsaved changes"; the error label shows a one-line
        # error string or stays empty.
        status_frame = ttk.LabelFrame(parent, text="Status")
        status_frame.grid(
            row=4, column=0, columnspan=2, sticky="ew", padx=8, pady=(12, 4)
        )

        self._dirty_label = ttk.Label(
            status_frame, textvariable=self._dirty_text
        )
        self._dirty_label.grid(row=0, column=0, sticky="w", padx=6, pady=4)

        self._error_label = ttk.Label(
            status_frame, textvariable=self._error_text, foreground="red"
        )
        self._error_label.grid(row=1, column=0, sticky="we", padx=6, pady=(0, 4))

        self._cursor_label = ttk.Label(
            status_frame, textvariable=self._cursor_text
        )
        self._cursor_label.grid(row=2, column=0, sticky="w", padx=6, pady=(0, 4))

        self._localization_label = ttk.Label(
            status_frame,
            textvariable=self._localization_text,
            wraplength=220,
            justify='left',
        )
        self._localization_label.grid(row=3, column=0, sticky="we", padx=6, pady=(0, 4))

        self._navigation_label = ttk.Label(
            status_frame,
            textvariable=self._navigation_text,
            wraplength=220,
            justify='left',
        )
        self._navigation_label.grid(row=4, column=0, sticky="we", padx=6, pady=(0, 4))

        # Save / Reload buttons. Click handlers are stubs; Task 11
        # wires them to the validator / atomic-write bridge.
        button_frame = ttk.Frame(parent)
        button_frame.grid(
            row=5, column=0, columnspan=2, sticky="ew", padx=8, pady=(8, 8)
        )

        self._save_button = ttk.Button(
            button_frame, text="Save", command=self._invoke_save
        )
        self._save_button.grid(row=0, column=0, sticky="ew", padx=(0, 4))

        self._reload_button = ttk.Button(
            button_frame, text="Reload", command=self._invoke_reload
        )
        self._reload_button.grid(row=0, column=1, sticky="ew", padx=(4, 0))

        self._locate_self_button = ttk.Button(
            button_frame,
            text="Locate Self",
            command=self._invoke_locate_self,
        )
        self._locate_self_button.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0))

        self._navigate_to_exhibit_button = ttk.Button(
            button_frame,
            text="Go To Exhibit",
            command=self._invoke_navigate_to_exhibit,
        )
        self._navigate_to_exhibit_button.grid(
            row=2,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=(8, 0),
        )

        self._cancel_navigation_button = ttk.Button(
            button_frame,
            text="Cancel Navigation",
            command=self._invoke_cancel_navigation,
        )
        self._cancel_navigation_button.grid(
            row=3,
            column=0,
            columnspan=2,
            sticky="ew",
            pady=(8, 0),
        )

        button_frame.columnconfigure(0, weight=1)
        button_frame.columnconfigure(1, weight=1)

        parent.columnconfigure(0, minsize=80)
        parent.columnconfigure(1, weight=1)

    def _update_scroll_region(self, _event: Optional[tk.Event] = None) -> None:
        if self._scroll_canvas is None or self._scroll_window_id is None:
            return
        self._scroll_canvas.configure(scrollregion=self._scroll_canvas.bbox("all"))
        width = self._scroll_canvas.winfo_width()
        if width > 1:
            self._scroll_canvas.itemconfigure(self._scroll_window_id, width=width)

    def _bind_mousewheel(self, _event: Optional[tk.Event] = None) -> None:
        if self._mousewheel_bound:
            return
        self.bind_all("<MouseWheel>", self._on_mousewheel, add="+")
        self.bind_all("<Button-4>", self._on_mousewheel_linux, add="+")
        self.bind_all("<Button-5>", self._on_mousewheel_linux, add="+")
        self._mousewheel_bound = True

    def _unbind_mousewheel(self, _event: Optional[tk.Event] = None) -> None:
        if not self._mousewheel_bound:
            return
        try:
            self.unbind_all("<MouseWheel>")
            self.unbind_all("<Button-4>")
            self.unbind_all("<Button-5>")
        finally:
            self._mousewheel_bound = False

    def _scroll_units(self, units: int) -> None:
        if self._scroll_canvas is None or units == 0:
            return
        self._scroll_canvas.yview_scroll(units, "units")

    def _on_mousewheel(self, event: tk.Event) -> None:
        delta = getattr(event, "delta", 0)
        if delta == 0:
            return
        units = -1 if delta > 0 else 1
        self._scroll_units(units)

    def _on_mousewheel_linux(self, event: tk.Event) -> None:
        number = getattr(event, "num", 0)
        if number == 4:
            self._scroll_units(-1)
        elif number == 5:
            self._scroll_units(1)

    def _scroll_parent(self) -> tk.Misc:
        return self._widget_parent()

    # ------------------------------------------------------------------
    # Public state setters / getters
    # ------------------------------------------------------------------

    def set_dirty(self, dirty: bool) -> None:
        """Update the dirty indicator.

        Parameters
        ----------
        dirty:
            ``True`` shows the "Unsaved changes" message; ``False``
            shows "Clean". The method is idempotent and may be
            called repeatedly.
        """
        self._dirty_text.set(DIRTY_DIRTY_TEXT if dirty else DIRTY_CLEAN_TEXT)

    def set_error(self, message: Optional[str]) -> None:
        """Update the error indicator.

        Parameters
        ----------
        message:
            ``None`` or an empty string clears the indicator. Any
            other string is shown verbatim on the error label.
        """
        if message is None:
            self._error_text.set(ERROR_NONE_TEXT)
        else:
            self._error_text.set(str(message))

    def set_cursor_position(self, message: Optional[str]) -> None:
        if message is None or str(message).strip() == "":
            self._cursor_text.set(CURSOR_UNKNOWN_TEXT)
        else:
            self._cursor_text.set(str(message))

    def set_current_map(self, map_path: Optional[Path]) -> None:
        if map_path is None:
            self._map_text.set(MAP_UNKNOWN_TEXT)
            return
        path = Path(map_path)
        self._map_text.set(f"Map: {path.name}")
        label = self._label_for_map(path)
        if label is not None:
            self._map_var.set(label)

    def set_localization_status(self, message: Optional[str]) -> None:
        if message is None or str(message).strip() == '':
            self._localization_text.set(LOCALIZATION_IDLE_TEXT)
        else:
            self._localization_text.set(str(message))

    def set_navigation_status(self, message: Optional[str]) -> None:
        if message is None or str(message).strip() == '':
            self._navigation_text.set(NAVIGATION_IDLE_TEXT)
        else:
            self._navigation_text.set(str(message))

    def set_navigation_busy(self, busy: bool) -> None:
        self._navigate_to_exhibit_button.configure(
            state='disabled' if busy else 'normal'
        )
        self._cancel_navigation_button.configure(
            state='normal' if busy else 'disabled'
        )

    def set_localization_busy(self, busy: bool) -> None:
        self._locate_self_button.configure(
            state='disabled' if busy else 'normal'
        )

    def set_navigation_cancel_enabled(self, enabled: bool) -> None:
        self._cancel_navigation_button.configure(
            state='normal' if enabled else 'disabled'
        )

    def get_selected_exhibit_id(self) -> str:
        """Return the currently selected exhibit ID.

        Returns the empty string when nothing is selected. The
        returned value is guaranteed to be a member of the active
        catalog, or the empty string if the catalog has not been
        loaded yet.
        """
        current = self._exhibit_combobox.get()
        if not current:
            return self._current_exhibit_id
        if self._catalog is not None and is_known_exhibit_id(
            current, catalog=self._catalog
        ):
            return current
        if not self._exhibit_ids:
            return ""
        if current in self._exhibit_ids:
            return current
        return ""

    def get_tool_mode(self) -> str:
        """Return the active tool mode (``"region"`` or ``"pose"``).

        Falls back to the first entry of :data:`TOOL_MODES` if the
        underlying ``StringVar`` somehow holds an unknown value.
        """
        mode = self._tool_mode_var.get()
        if mode not in TOOL_MODES:
            return TOOL_MODES[0]
        return mode

    def set_available_maps(self, maps: Sequence[tuple[str, Path]]) -> None:
        self._available_maps = [(str(label), Path(path)) for label, path in maps]
        self._map_combobox["values"] = tuple(label for label, _ in self._available_maps)
        if self._available_maps and not self._map_var.get().strip():
            self._map_var.set(self._available_maps[0][0])

    def get_selected_map_path(self) -> Optional[Path]:
        label = self._map_var.get().strip()
        for candidate_label, candidate_path in self._available_maps:
            if candidate_label == label:
                return Path(candidate_path)
        return None

    def _label_for_map(self, path: Path) -> Optional[str]:
        resolved = Path(path)
        for candidate_label, candidate_path in self._available_maps:
            if Path(candidate_path) == resolved:
                return candidate_label
        return None

    def refresh_exhibit_list(self, catalog: Catalog) -> None:
        """Repopulate the exhibit ID dropdown from ``catalog``.

        Preserves the current selection when the chosen ID is still
        present in the new catalog; otherwise the selection is
        cleared and the operator must pick again. This keeps the
        sidebar usable across re-loads triggered by Reload.

        Parameters
        ----------
        catalog:
            A :class:`~museum_pointing_selector_gui.data_adapters.Catalog`
            instance - the same object returned by
            :func:`~museum_pointing_selector_gui.data_adapters.load_catalog`.
            The catalog is stored internally so subsequent
            :meth:`get_selected_exhibit_id` calls can validate the
            selection without re-parsing the YAML.
        """
        self._catalog = catalog
        self._exhibit_ids = list(catalog.exhibit_ids)

        previous = self._exhibit_combobox.get() or self._current_exhibit_id
        self._exhibit_combobox["values"] = tuple(self._exhibit_ids)

        if previous and previous in self._exhibit_ids:
            self._exhibit_combobox.set(previous)
            self._current_exhibit_id = previous
        elif self._exhibit_ids:
            self._exhibit_combobox.set(self._exhibit_ids[0])
            self._current_exhibit_id = self._exhibit_ids[0]
        else:
            self._exhibit_combobox.set("")
            self._current_exhibit_id = ""

    # ------------------------------------------------------------------
    # Internal event handlers / stubs
    # ------------------------------------------------------------------

    def _on_exhibit_changed(self, _event: Optional[tk.Event] = None) -> None:
        current = self._exhibit_combobox.get()
        if self._catalog is not None and is_known_exhibit_id(
            current, catalog=self._catalog
        ):
            self._current_exhibit_id = current
        elif current in self._exhibit_ids:
            self._current_exhibit_id = current
        else:
            self._current_exhibit_id = ""

    def _invoke_save(self) -> None:
        self._on_save()

    def _invoke_reload(self) -> None:
        self._on_reload()

    def _invoke_load_map(self) -> None:
        selected = self.get_selected_map_path()
        if selected is not None:
            self._on_load_map(selected)

    def _invoke_locate_self(self) -> None:
        self._on_locate_self()

    def _invoke_navigate_to_exhibit(self) -> None:
        self._on_navigate_to_exhibit()

    def _invoke_cancel_navigation(self) -> None:
        self._on_cancel_navigation()

    @staticmethod
    def _default_save() -> None:
        """Default Save handler. Replaced by the GUI shell in Task 11."""

    @staticmethod
    def _default_reload() -> None:
        """Default Reload handler. Replaced by the GUI shell in Task 11."""

    @staticmethod
    def _default_load_map(_map_path: Optional[Path] = None) -> None:
        return None

    @staticmethod
    def _default_locate_self() -> None:
        return None

    @staticmethod
    def _default_navigate_to_exhibit() -> None:
        return None

    @staticmethod
    def _default_cancel_navigation() -> None:
        return None


__all__ = [
    "CURSOR_UNKNOWN_TEXT",
    "DIRTY_CLEAN_TEXT",
    "DIRTY_DIRTY_TEXT",
    "ERROR_NONE_TEXT",
    "LOCALIZATION_IDLE_TEXT",
    "MAP_UNKNOWN_TEXT",
    "NAVIGATION_IDLE_TEXT",
    "Sidebar",
    "TOOL_MODES",
    "TOOL_MODE_LABELS",
]
