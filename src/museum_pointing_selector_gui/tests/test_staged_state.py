"""Pure-logic tests for the in-memory staged annotation state.

:mod:`museum_pointing_selector_gui.staged_state.model.AnnotationState`
is the single source of truth inside the GUI for:

* the loaded semantic-map file (path, mtime, content-hash snapshot);
* the original exhibit list as it appeared on disk at load time;
* the staged exhibit list with create / update / delete operations
  applied;
* the currently selected exhibit id and annotation index;
* the dirty and conflict predicates derived from those snapshots.

It is deliberately filesystem-free: the only I/O it does is reading
and re-stat'ing the loaded file to detect external modifications.
The tests in this file therefore drive the state through its full
public surface (``load_from_file``, ``stage_create``,
``stage_update``, ``stage_delete``, ``is_dirty``, ``has_conflict``,
``get_staged``) and verify the contract that the GUI shell builds
on top of.

All tests are deterministic and do not require a display, a running
ROS stack, or any GUI toolkit.
"""

from __future__ import annotations

import copy
import hashlib
import os
import textwrap
import time
from pathlib import Path
from typing import Dict

import pytest

from museum_pointing_selector_gui.staged_state import AnnotationState


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------


@pytest.fixture()
def semantic_map_file(tmp_path: Path) -> Path:
    """Write a small but valid semantic-map file and return its path.

    The file contains two exhibits (``exhibit_alpha`` with a pose,
    ``exhibit_beta`` with a region) plus the bounds and the
    ``schema_version`` the validator expects.
    """
    path = tmp_path / "semantic_map.yaml"
    path.write_text(
        textwrap.dedent(
            """
            schema_version: "1.0.0"
            bounds:
              frame: map
              x_min: -6.65
              y_min: -8.20
              x_max:  6.45
              y_max:  2.30
            exhibits:
              - id: exhibit_alpha
                frame: map
                label: Alpha exhibit
                pose:
                  x: 0.0
                  y: 0.0
                  yaw: 0.0
                aliases:
                  - exhibit_alpha
              - id: exhibit_beta
                frame: map
                label: Beta exhibit
                region:
                  x_min: 1.0
                  y_min: 1.0
                  x_max: 2.0
                  y_max: 2.0
                aliases:
                  - exhibit_beta
            """
        ),
        encoding="utf-8",
    )
    return path


@pytest.fixture()
def loaded_state(semantic_map_file: Path) -> AnnotationState:
    """A fresh ``AnnotationState`` with the sample file loaded."""
    state = AnnotationState()
    state.load_from_file(semantic_map_file)
    return state


# ---------------------------------------------------------------------------
# Initial state and load_from_file
# ---------------------------------------------------------------------------


def test_fresh_state_is_clean_and_no_conflict() -> None:
    """A state that has never loaded a file must be clean and conflict-free."""
    state = AnnotationState()
    assert state.file_path is None
    assert state.original_file_mtime is None
    assert state.original_file_hash is None
    assert state.current_exhibits == []
    assert state.staged_exhibits == []
    assert state.is_dirty() is False
    assert state.has_conflict() is False
    assert state.get_conflict_reason() == ""


def test_load_from_file_captures_mtime_and_hash(
    semantic_map_file: Path,
) -> None:
    """``load_from_file`` records the on-disk mtime and SHA-256 hash."""
    state = AnnotationState()
    state.load_from_file(semantic_map_file)

    assert state.file_path == semantic_map_file
    assert state.original_file_mtime is not None
    assert state.original_file_mtime == pytest.approx(
        semantic_map_file.stat().st_mtime, abs=0.5
    )
    assert state.original_file_hash is not None
    assert state.original_file_hash == hashlib.sha256(
        semantic_map_file.read_bytes()
    ).hexdigest()
    assert len(state.staged_exhibits) == 2
    assert [e["id"] for e in state.staged_exhibits] == [
        "exhibit_alpha",
        "exhibit_beta",
    ]
    # Selection is reset on load.
    assert state.selected_exhibit_id is None
    assert state.selected_annotation_index is None


def test_load_from_file_rejects_missing(tmp_path: Path) -> None:
    """A non-existent file raises ``FileNotFoundError``."""
    state = AnnotationState()
    with pytest.raises(FileNotFoundError):
        state.load_from_file(tmp_path / "no_such.yaml")


def test_load_from_file_rejects_directory(tmp_path: Path) -> None:
    """A directory path raises ``IsADirectoryError``."""
    state = AnnotationState()
    with pytest.raises(IsADirectoryError):
        state.load_from_file(tmp_path)


def test_load_from_file_rejects_non_dict_top_level(tmp_path: Path) -> None:
    """A top-level list must be rejected with a ``ValueError``."""
    bad = tmp_path / "list.yaml"
    bad.write_text("- 1\n- 2\n", encoding="utf-8")
    state = AnnotationState()
    with pytest.raises(ValueError):
        state.load_from_file(bad)


def test_load_from_file_rejects_non_list_exhibits(tmp_path: Path) -> None:
    """``exhibits: {...}`` (a mapping) must be rejected with ValueError."""
    bad = tmp_path / "bad.yaml"
    bad.write_text(
        "exhibits:\n  id: foo\n", encoding="utf-8"
    )
    state = AnnotationState()
    with pytest.raises(ValueError):
        state.load_from_file(bad)


def test_load_from_file_accepts_missing_exhibits(tmp_path: Path) -> None:
    """An ``exhibits:`` field that is absent is treated as ``[]``."""
    no_exhibits = tmp_path / "no_exhibits.yaml"
    no_exhibits.write_text("schema_version: '1.0.0'\n", encoding="utf-8")
    state = AnnotationState()
    state.load_from_file(no_exhibits)
    assert state.staged_exhibits == []
    assert state.current_exhibits == []
    assert state.is_dirty() is False


def test_load_replaces_previous_snapshot(
    loaded_state: AnnotationState,
    tmp_path: Path,
) -> None:
    """A second ``load_from_file`` wipes the prior staged edits."""
    loaded_state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "this will be discarded",
            "pose": {"x": 99.0, "y": 99.0},
        },
    )
    assert loaded_state.is_dirty()

    # Re-load the same file: the staged edits must be wiped.
    loaded_state.load_from_file(loaded_state.file_path)
    alpha = next(
        e for e in loaded_state.staged_exhibits if e["id"] == "exhibit_alpha"
    )
    assert alpha["label"] == "Alpha exhibit"
    assert alpha["pose"]["x"] == pytest.approx(0.0)
    assert loaded_state.is_dirty() is False


# ---------------------------------------------------------------------------
# stage_create / stage_update / stage_delete
# ---------------------------------------------------------------------------


def test_stage_create_appends_entry(loaded_state: AnnotationState) -> None:
    """``stage_create`` appends a deep copy and flips dirty on."""
    initial_count = len(loaded_state.staged_exhibits)
    new_entry = {
        "id": "exhibit_gamma",
        "frame": "map",
        "label": "Gamma",
        "pose": {"x": 1.0, "y": 1.0},
    }
    loaded_state.stage_create(new_entry)

    assert len(loaded_state.staged_exhibits) == initial_count + 1
    appended = loaded_state.staged_exhibits[-1]
    assert appended["id"] == "exhibit_gamma"
    # The staged copy must not be the same object the caller passed.
    assert appended is not new_entry
    assert loaded_state.is_dirty() is True


def test_stage_create_rejects_duplicate_id(loaded_state: AnnotationState) -> None:
    """An entry that is already staged must be rejected with ValueError."""
    with pytest.raises(ValueError) as excinfo:
        loaded_state.stage_create(
            {
                "id": "exhibit_alpha",
                "frame": "map",
                "label": "Duplicate",
                "pose": {"x": 0.0, "y": 0.0},
            }
        )
    assert "already staged" in str(excinfo.value)


def test_stage_create_rejects_missing_id(loaded_state: AnnotationState) -> None:
    """A create without an ``id`` field must be rejected with ValueError."""
    with pytest.raises(ValueError) as excinfo:
        loaded_state.stage_create(
            {
                "frame": "map",
                "label": "no id",
                "pose": {"x": 0.0, "y": 0.0},
            }
        )
    assert "id" in str(excinfo.value)


def test_stage_create_rejects_non_dict(loaded_state: AnnotationState) -> None:
    """A non-dict argument is rejected with ValueError."""
    with pytest.raises(ValueError):
        loaded_state.stage_create("exhibit_string")  # type: ignore[arg-type]


def test_stage_create_deep_copies_caller_input(
    loaded_state: AnnotationState,
) -> None:
    """Caller-side mutation must not leak into the staged state."""
    new_entry: Dict = {
        "id": "exhibit_gamma",
        "frame": "map",
        "label": "Original",
        "pose": {"x": 0.0, "y": 0.0},
    }
    loaded_state.stage_create(new_entry)
    new_entry["label"] = "MUTATED"
    new_entry["pose"]["x"] = 42.0

    appended = loaded_state.staged_exhibits[-1]
    assert appended["label"] == "Original"
    assert appended["pose"]["x"] == pytest.approx(0.0)


def test_stage_update_replaces_in_place(loaded_state: AnnotationState) -> None:
    """``stage_update`` replaces the entry at the matching index."""
    loaded_state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "Alpha (moved)",
            "pose": {"x": 1.0, "y": 1.0, "yaw": 0.5},
        },
    )
    alpha = next(
        e for e in loaded_state.staged_exhibits if e["id"] == "exhibit_alpha"
    )
    assert alpha["label"] == "Alpha (moved)"
    assert alpha["pose"]["x"] == pytest.approx(1.0)
    assert loaded_state.is_dirty() is True


def test_stage_update_rejects_id_mismatch(loaded_state: AnnotationState) -> None:
    """The replacement's id must equal the target id."""
    with pytest.raises(ValueError) as excinfo:
        loaded_state.stage_update(
            "exhibit_alpha",
            {
                "id": "exhibit_renamed",
                "frame": "map",
                "label": "renamed",
            },
        )
    assert "cannot change" in str(excinfo.value)


def test_stage_update_rejects_unknown_id(loaded_state: AnnotationState) -> None:
    """Updating a non-existent id must raise ``KeyError``."""
    with pytest.raises(KeyError):
        loaded_state.stage_update(
            "exhibit_does_not_exist",
            {"id": "exhibit_does_not_exist", "frame": "map", "label": "x"},
        )


def test_stage_update_rejects_non_string_id(loaded_state: AnnotationState) -> None:
    """A non-string target id must be rejected with ValueError."""
    with pytest.raises(ValueError):
        loaded_state.stage_update(  # type: ignore[arg-type]
            "", {"id": "exhibit_alpha", "frame": "map", "label": "x"}
        )


def test_stage_delete_removes_entry(loaded_state: AnnotationState) -> None:
    """``stage_delete`` removes the entry by id and flips dirty on."""
    initial_ids = [e["id"] for e in loaded_state.staged_exhibits]
    assert "exhibit_alpha" in initial_ids

    loaded_state.stage_delete("exhibit_alpha")
    remaining = [e["id"] for e in loaded_state.staged_exhibits]
    assert "exhibit_alpha" not in remaining
    assert loaded_state.is_dirty() is True


def test_stage_delete_clears_selection(loaded_state: AnnotationState) -> None:
    """Deleting the currently selected entry clears the selection."""
    loaded_state.selected_exhibit_id = "exhibit_alpha"
    loaded_state.selected_annotation_index = 0
    loaded_state.stage_delete("exhibit_alpha")
    assert loaded_state.selected_exhibit_id is None
    assert loaded_state.selected_annotation_index is None


def test_stage_delete_preserves_other_selection(
    loaded_state: AnnotationState,
) -> None:
    """Deleting an entry that is *not* the selected one keeps the selection."""
    loaded_state.selected_exhibit_id = "exhibit_beta"
    loaded_state.stage_delete("exhibit_alpha")
    assert loaded_state.selected_exhibit_id == "exhibit_beta"


def test_stage_delete_rejects_unknown_id(loaded_state: AnnotationState) -> None:
    """Deleting a non-existent id must raise ``KeyError``."""
    with pytest.raises(KeyError):
        loaded_state.stage_delete("exhibit_does_not_exist")


def test_stage_delete_rejects_non_string_id(loaded_state: AnnotationState) -> None:
    """A non-string target id must be rejected with ValueError."""
    with pytest.raises(ValueError):
        loaded_state.stage_delete("")  # type: ignore[arg-type]


# ---------------------------------------------------------------------------
# is_dirty transitions
# ---------------------------------------------------------------------------


def test_is_dirty_clean_after_load(loaded_state: AnnotationState) -> None:
    """A freshly loaded state must be clean (no staged changes)."""
    assert loaded_state.is_dirty() is False


def test_is_dirty_clean_after_idempotent_update(
    loaded_state: AnnotationState,
) -> None:
    """Re-staging the same entry with the same value must keep the state clean."""
    original = next(
        e for e in loaded_state.current_exhibits if e["id"] == "exhibit_alpha"
    )
    # ``stage_update`` deep-copies the entry; passing a copy of the
    # current state must be equal to the prior staged list.
    loaded_state.stage_update("exhibit_alpha", copy.deepcopy(original))
    assert loaded_state.is_dirty() is False


def test_is_dirty_true_after_delete_then_recreate(
    loaded_state: AnnotationState,
) -> None:
    """Deleting and re-creating an exhibit must still report dirty."""
    loaded_state.stage_delete("exhibit_alpha")
    loaded_state.stage_create(
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "Alpha (recreated)",
            "pose": {"x": 5.0, "y": 5.0},
        }
    )
    assert loaded_state.is_dirty() is True


# ---------------------------------------------------------------------------
# get_staged deep-copy semantics
# ---------------------------------------------------------------------------


def test_get_staged_is_deep_copy(loaded_state: AnnotationState) -> None:
    """``get_staged`` returns a deep copy the caller can mutate freely."""
    snapshot = loaded_state.get_staged()
    snapshot[0]["label"] = "MUTATED"
    snapshot[0]["pose"]["x"] = 99.0
    # Original staged list must be untouched.
    alpha = next(
        e for e in loaded_state.staged_exhibits if e["id"] == "exhibit_alpha"
    )
    assert alpha["label"] == "Alpha exhibit"
    assert alpha["pose"]["x"] == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# has_conflict / get_conflict_reason
# ---------------------------------------------------------------------------


def test_has_conflict_clean_after_load(loaded_state: AnnotationState) -> None:
    """A freshly loaded state must be conflict-free."""
    assert loaded_state.has_conflict() is False
    assert loaded_state.get_conflict_reason() == ""


def test_has_conflict_detects_external_modification(
    loaded_state: AnnotationState, semantic_map_file: Path
) -> None:
    """An external write to the file must be detected as a conflict.

    The detector re-stats mtime and SHA-256; either diverging is
    enough to flag a conflict.
    """
    assert loaded_state.has_conflict() is False

    # Force a higher mtime than the load snapshot, then change the
    # bytes. We sleep a tiny amount to guarantee a different
    # st_mtime on filesystems with 1-second resolution.
    time.sleep(0.05)
    new_bytes = semantic_map_file.read_bytes() + b"\n"
    semantic_map_file.write_bytes(new_bytes)
    os.utime(semantic_map_file, None)  # touch to current time

    assert loaded_state.has_conflict() is True
    reason = loaded_state.get_conflict_reason()
    assert "changed on disk" in reason
    assert loaded_state.is_dirty() is False  # staged list unchanged


def test_has_conflict_detects_mtime_touch_with_same_content(
    loaded_state: AnnotationState, semantic_map_file: Path
) -> None:
    """A pure ``touch`` (same bytes, different mtime) is also a conflict.

    The detector uses mtime as the cheap pre-check; if the mtime
    differs but the content hash matches it still flags a conflict
    so the GUI can warn the operator.
    """
    time.sleep(0.05)
    os.utime(semantic_map_file, None)
    assert loaded_state.has_conflict() is True
    reason = loaded_state.get_conflict_reason()
    assert "mtime" in reason


def test_has_conflict_detects_missing_file(
    loaded_state: AnnotationState, semantic_map_file: Path
) -> None:
    """Removing the file from disk is reported as a conflict."""
    semantic_map_file.unlink()
    assert loaded_state.has_conflict() is True
    assert "missing" in loaded_state.get_conflict_reason()


def test_get_conflict_reason_empty_when_clean(
    loaded_state: AnnotationState,
) -> None:
    """``get_conflict_reason`` returns the empty string when clean."""
    assert loaded_state.get_conflict_reason() == ""


def test_fresh_state_has_no_conflict() -> None:
    """A state that has never loaded a file has no conflict to report."""
    state = AnnotationState()
    assert state.has_conflict() is False
    assert state.get_conflict_reason() == ""
