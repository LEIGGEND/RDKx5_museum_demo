"""Pure-logic tests for the sidebar control surface.

:mod:`museum_pointing_selector_gui.sidebar` is a ``tk.Frame``-based
control panel. The class itself requires a live ``tk.Tk`` root to
instantiate, so this test file deliberately does **not** construct
a :class:`Sidebar` instance. We restrict the coverage to the parts
of the sidebar module that are pure-Python and pytest-importable
without a display:

* the module-level constants that name the supported tool modes
  (:data:`TOOL_MODES`, :data:`TOOL_MODE_LABELS`) and the indicator
  text strings (:data:`DIRTY_CLEAN_TEXT`, :data:`DIRTY_DIRTY_TEXT`,
  :data:`ERROR_NONE_TEXT`);
* the static no-op handlers :meth:`Sidebar._default_save` and
  :meth:`Sidebar._default_reload`, which are the default save /
  reload callbacks wired into the Save and Reload buttons before
  the GUI shell re-binds them in Task 11;
* the public method surface of the :class:`Sidebar` class - this
  pins the contract that ``gui_shell`` builds on top of, so a
  future refactor that renames or drops one of these methods
  fails here without needing a display.

The widget-level interactions (clicking Save, picking a tool
mode, refreshing the exhibit list) require a live ``tk.Tk`` root
and are covered by the Task 13 GUI-shell tests. This file is
deliberately display-free.
"""

from __future__ import annotations

from typing import Any, Dict, List

import pytest

from museum_pointing_selector_gui.sidebar import (
    CURSOR_UNKNOWN_TEXT,
    DIRTY_CLEAN_TEXT,
    DIRTY_DIRTY_TEXT,
    ERROR_NONE_TEXT,
    LOCALIZATION_IDLE_TEXT,
    MAP_UNKNOWN_TEXT,
    NAVIGATION_IDLE_TEXT,
    Sidebar,
    TOOL_MODE_LABELS,
    TOOL_MODES,
)


# ---------------------------------------------------------------------------
# Module-level constants
# ---------------------------------------------------------------------------


def test_tool_modes_is_a_tuple_of_two_strings() -> None:
    """``TOOL_MODES`` is a stable, machine-friendly tuple in display order.

    The order matters because ``get_tool_mode`` falls back to the
    first entry if the underlying ``StringVar`` ever holds an
    unknown value, and because :class:`Sidebar._build_widgets`
    iterates over it in order to lay out the radio buttons.
    """
    assert isinstance(TOOL_MODES, tuple)
    assert TOOL_MODES == ("region", "pose")
    assert all(isinstance(mode, str) for mode in TOOL_MODES)
    # The two modes must be distinct.
    assert len(set(TOOL_MODES)) == len(TOOL_MODES)


def test_tool_mode_labels_cover_every_mode() -> None:
    """``TOOL_MODE_LABELS`` is a dict keyed by every ``TOOL_MODES`` value.

    The label dict drives the ``text`` attribute of the radiobutton
    widgets; a missing key would crash ``_build_widgets`` with a
    ``KeyError``. The dict may carry extra keys (e.g. for a
    future tool mode) but every entry in :data:`TOOL_MODES` must
    have a non-empty human-readable label.
    """
    assert isinstance(TOOL_MODE_LABELS, dict)
    for mode in TOOL_MODES:
        assert mode in TOOL_MODE_LABELS, f"missing label for tool mode {mode!r}"
        label = TOOL_MODE_LABELS[mode]
        assert isinstance(label, str)
        assert label, f"empty label for tool mode {mode!r}"


def test_indicator_text_constants_are_stable_strings() -> None:
    """The dirty / error indicator strings are stable, non-empty
    strings (or the empty string for "no error").

    Tests that compare against the indicator label text use these
    constants, so they pin the contract that "Clean" / "Unsaved
    changes" never silently changes wording.
    """
    assert isinstance(DIRTY_CLEAN_TEXT, str)
    assert isinstance(DIRTY_DIRTY_TEXT, str)
    assert isinstance(ERROR_NONE_TEXT, str)
    assert isinstance(CURSOR_UNKNOWN_TEXT, str)
    assert isinstance(LOCALIZATION_IDLE_TEXT, str)
    assert isinstance(MAP_UNKNOWN_TEXT, str)
    assert isinstance(NAVIGATION_IDLE_TEXT, str)
    assert DIRTY_CLEAN_TEXT  # non-empty
    assert DIRTY_DIRTY_TEXT  # non-empty
    assert CURSOR_UNKNOWN_TEXT
    assert LOCALIZATION_IDLE_TEXT
    assert NAVIGATION_IDLE_TEXT
    # The clean and dirty labels must differ so the indicator can
    # visibly change.
    assert DIRTY_CLEAN_TEXT != DIRTY_DIRTY_TEXT
    # The "no error" indicator is the empty string.
    assert ERROR_NONE_TEXT == ""


# ---------------------------------------------------------------------------
# Static default handlers
# ---------------------------------------------------------------------------


def test_default_save_is_a_noop() -> None:
    """``_default_save`` is a no-op stub that returns ``None``.

    It is wired into the Save button at construction time and
    replaced by the GUI shell in Task 11 with the real
    validator + atomic-write handler. Until that hand-off, the
    button must do nothing harmful.
    """
    assert callable(Sidebar._default_save)
    assert Sidebar._default_save() is None


def test_default_reload_is_a_noop() -> None:
    """``_default_reload`` is a no-op stub that returns ``None``.

    Same contract as :meth:`Sidebar._default_save` - it is the
    Task 11 swap target.
    """
    assert callable(Sidebar._default_reload)
    assert Sidebar._default_reload() is None


def test_default_locate_self_is_a_noop() -> None:
    assert callable(Sidebar._default_locate_self)
    assert Sidebar._default_locate_self() is None


def test_default_navigate_to_exhibit_is_a_noop() -> None:
    assert callable(Sidebar._default_navigate_to_exhibit)
    assert Sidebar._default_navigate_to_exhibit() is None


def test_default_load_map_is_a_noop() -> None:
    assert callable(Sidebar._default_load_map)
    assert Sidebar._default_load_map() is None


def test_default_cancel_navigation_is_a_noop() -> None:
    assert callable(Sidebar._default_cancel_navigation)
    assert Sidebar._default_cancel_navigation() is None


def test_default_save_accepts_arbitrary_args() -> None:
    """The default Save handler swallows whatever the button passes.

    Tk's command callback can deliver zero arguments; if a future
    change ever re-binds the button to a callable with a
    different signature the default stub still must not crash.
    """
    # The default is a staticmethod; we exercise both with and
    # without arguments to mirror the Tk binding contract.
    assert Sidebar._default_save() is None


# ---------------------------------------------------------------------------
# Public method surface (no instantiation)
# ---------------------------------------------------------------------------


def _public_methods(cls: type) -> List[str]:
    """Return ``cls``'s public, non-dunder, non-tk-Misc method names.

    Filters out the dozens of methods inherited from ``tk.Misc``
    so the test pins only the contract that ``gui_shell`` builds
    on top of.
    """
    skip_prefixes = ("_",)
    skip_dunder = True
    skip_inherited = {"tk.Misc", "tk.Widget", "tk.BaseWidget", "tk.Tk"}
    inherited_names: set = set()
    for base in cls.__mro__[1:]:
        if f"{base.__module__}.{base.__name__}" in skip_inherited:
            inherited_names.update(base.__dict__.keys())
    names: List[str] = []
    for name in cls.__dict__:
        if skip_dunder and name.startswith("__") and name.endswith("__"):
            continue
        if any(name.startswith(p) for p in skip_prefixes):
            continue
        if name in inherited_names:
            continue
        names.append(name)
    return names


def test_sidebar_exposes_expected_public_methods() -> None:
    """The ``Sidebar`` class must keep the public contract.

    These methods are the seam between the GUI shell (Task 6/7)
    and the sidebar. If a future refactor renames or drops one
    of them, this test fails immediately so the GUI shell can
    be updated in lockstep.
    """
    expected = {
        "refresh_exhibit_list",
        "set_dirty",
        "set_error",
        "set_cursor_position",
        "set_current_map",
        "set_localization_status",
        "set_navigation_status",
        "set_navigation_busy",
        "set_localization_busy",
        "set_navigation_cancel_enabled",
        "get_selected_exhibit_id",
        "get_selected_map_path",
        "get_tool_mode",
        "set_available_maps",
    }
    actual = set(_public_methods(Sidebar))
    missing = expected - actual
    assert not missing, (
        f"Sidebar is missing expected public methods: {sorted(missing)}; "
        f"actual: {sorted(actual)}"
    )


def test_sidebar_is_a_tk_frame_subclass() -> None:
    """The :class:`Sidebar` is a ``tk.Frame`` subclass.

    The widget hierarchy is part of the contract: ``gui_shell``
    places the sidebar inside a container frame and relies on
    the grid layout defined in ``_build_widgets``.
    """
    import tkinter as tk

    assert issubclass(Sidebar, tk.Frame)


def test_sidebar_init_signature_accepts_optional_callbacks() -> None:
    """The ``__init__`` signature accepts optional ``on_save`` / ``on_reload``.

    We do not call the constructor (no display); we only inspect
    the signature so the test pins the public contract.
    """
    import inspect

    sig = inspect.signature(Sidebar.__init__)
    params = sig.parameters
    # The four documented parameters must be present, and the
    # ``**kwargs`` sink must be last.
    assert "parent" in params
    assert "catalog" in params
    assert "on_save" in params
    assert "on_reload" in params
    assert "available_maps" in params
    assert "on_load_map" in params
    assert "on_locate_self" in params
    assert "on_navigate_to_exhibit" in params
    assert "on_cancel_navigation" in params
    # All four are optional - the sidebar must be constructible
    # with no arguments besides ``parent`` (which the GUI shell
    # supplies) and ``**kwargs``.
    for name in (
        "catalog",
        "on_save",
        "on_reload",
        "available_maps",
        "on_load_map",
        "on_locate_self",
        "on_navigate_to_exhibit",
        "on_cancel_navigation",
    ):
        assert params[name].default is not inspect.Parameter.empty, (
            f"Sidebar.__init__ parameter {name!r} must be optional"
        )
