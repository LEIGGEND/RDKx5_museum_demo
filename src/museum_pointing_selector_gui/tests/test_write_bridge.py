"""Tests for the save/reload bridge.

These tests exercise the contract called out in the Task 8
deliverable:

  * save() validates via the existing semantic_map_validator before
    any byte hits disk;
  * save() uses the temp-file + os.replace atomic write contract from
    scripts/museum_pointing_annotate.py:333;
  * save() returns errors without clearing staged state on failure;
  * save() updates the on-disk snapshot on success;
  * reload() discards staged edits and re-reads from disk.

The tests use temp directories under pytest's ``tmp_path`` so they
do not touch the operator's real ``semantic_map.yaml``.
"""

from __future__ import annotations

import copy
import hashlib
import textwrap
from pathlib import Path

import pytest
import yaml

from museum_pointing_selector.semantic_map_validator import (
    SemanticMapError,
    validate_semantic_map_file,
)

from museum_pointing_selector_gui.staged_state import AnnotationState
from museum_pointing_selector_gui.write_bridge import (
    ReloadResult,
    SaveResult,
    WriteBridge,
)


SCHEMA_PATH = (
    Path(__file__).resolve().parent
    / "fixtures"
    / "valid_semantic_map.yaml"
).parent.parent.parent / (
    "museum_pointing_selector/config/semantic_map.schema.yaml"
)


# Resolve the real schema path that ships with museum_pointing_selector.
# We do not depend on it being on sys.path; tests fall back to the
# validator's built-in defaults if the schema is missing.
def _resolve_schema_path() -> Path:
    candidates = [
        Path(
            "/root/robot_ws/src/museum_pointing_selector/config/"
            "semantic_map.schema.yaml"
        ),
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return candidates[0]  # best-effort; validator falls back to defaults


SCHEMA_PATH_RESOLVED = _resolve_schema_path()


VALID_FIXTURE = (
    Path(__file__).resolve().parent / "fixtures" / "valid_semantic_map.yaml"
)
INVALID_FIXTURE = (
    Path(__file__).resolve().parent / "fixtures" / "invalid_semantic_map.yaml"
)


@pytest.fixture
def bridge() -> WriteBridge:
    return WriteBridge(schema_path=SCHEMA_PATH_RESOLVED)


def _copy_fixture(tmp_path: Path, src: Path) -> Path:
    """Copy a fixture YAML to a unique temp path and return the new path."""
    dest = tmp_path / src.name
    dest.write_bytes(src.read_bytes())
    return dest


def _load_state(bridge: WriteBridge, path: Path) -> AnnotationState:
    state = AnnotationState()
    state.load_from_file(path)
    return state


# ---------------------------------------------------------------------------
# Happy path
# ---------------------------------------------------------------------------


def test_save_round_trip(tmp_path: Path, bridge: WriteBridge) -> None:
    """Load, edit, save, reload: content matches what was staged."""
    target = _copy_fixture(tmp_path, VALID_FIXTURE)
    state = _load_state(bridge, target)

    # Stage a meaningful edit: move alpha and add a new entry.
    state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "Alpha exhibit (moved)",
            "pose": {"x": 1.5, "y": -0.5, "yaw": 0.7854},
            "aliases": ["exhibit_alpha", "alpha"],
        },
    )
    state.stage_create(
        {
            "id": "exhibit_gamma",
            "frame": "map",
            "label": "Gamma exhibit",
            "region": {
                "x_min": -3.0,
                "y_min": -3.0,
                "x_max": -2.0,
                "y_max": -2.0,
            },
            "aliases": ["exhibit_gamma"],
        }
    )
    assert state.is_dirty()

    original_mtime = state.original_file_mtime
    original_hash = state.original_file_hash

    result = bridge.save(state)
    assert result.success is True
    assert result.file_written is True
    assert result.errors == []

    # On-disk snapshot refreshed; not dirty anymore.
    assert state.is_dirty() is False
    assert state.has_conflict() is False
    assert state.original_file_mtime is not None
    assert state.original_file_mtime > original_mtime
    assert state.original_file_hash != original_hash

    # The on-disk file validates.
    semantic_map = validate_semantic_map_file(target, SCHEMA_PATH_RESOLVED)
    assert set(semantic_map.exhibit_ids) == {
        "exhibit_alpha",
        "exhibit_beta",
        "exhibit_gamma",
    }

    # Reload: staged and current both reflect the new state.
    reload_result = bridge.reload(state)
    assert reload_result.success is True
    assert reload_result.file_reloaded is True
    assert reload_result.errors == []

    reloaded_ids = [e["id"] for e in state.staged_exhibits]
    assert reloaded_ids == ["exhibit_alpha", "exhibit_beta", "exhibit_gamma"]
    alpha = next(e for e in state.staged_exhibits if e["id"] == "exhibit_alpha")
    assert alpha["pose"]["x"] == pytest.approx(1.5)
    assert alpha["pose"]["y"] == pytest.approx(-0.5)
    assert alpha["label"] == "Alpha exhibit (moved)"

    # current_exhibits is a deep copy, not an alias of staged.
    state.staged_exhibits[0]["label"] = "MUTATED"
    assert state.current_exhibits[0]["label"] == "Alpha exhibit (moved)"


# ---------------------------------------------------------------------------
# Validation failure: no byte hits disk
# ---------------------------------------------------------------------------


def test_save_invalid_keeps_file_unchanged(tmp_path: Path, bridge: WriteBridge) -> None:
    """Invalid staged edits must not touch the on-disk file."""
    target = _copy_fixture(tmp_path, VALID_FIXTURE)
    state = _load_state(bridge, target)

    pre_bytes = target.read_bytes()
    pre_mtime = target.stat().st_mtime
    pre_hash = hashlib.sha256(pre_bytes).hexdigest()

    # Stage a deliberately invalid entry: bad id pattern, bad frame,
    # out-of-bounds pose, no aliases/region -- the validator must
    # reject the document wholesale.
    state.stage_create(
        {
            "id": "NOT-LOWER-CASE",
            "frame": "not_in_allowed_frames",
            "label": "deliberately invalid",
            "pose": {"x": 999.0, "y": 999.0},
        }
    )

    result = bridge.save(state)
    assert result.success is False
    assert result.file_written is False
    assert result.errors  # at least one error line

    # The on-disk file is byte-for-byte unchanged.
    post_bytes = target.read_bytes()
    assert post_bytes == pre_bytes
    assert target.stat().st_mtime == pre_mtime
    assert hashlib.sha256(post_bytes).hexdigest() == pre_hash

    # Staged state is intact: the operator can fix and retry.
    assert len(state.staged_exhibits) == 3
    invalid_entry = state.staged_exhibits[-1]
    assert invalid_entry["id"] == "NOT-LOWER-CASE"
    assert invalid_entry["frame"] == "not_in_allowed_frames"

    # No temp file left behind.
    leftover = list(target.parent.glob("_write_bridge_*.yaml"))
    assert leftover == []


# ---------------------------------------------------------------------------
# Reload discards staged edits
# ---------------------------------------------------------------------------


def test_reload_discards_staged(tmp_path: Path, bridge: WriteBridge) -> None:
    """Reload drops in-memory staged edits and re-reads from disk."""
    target = _copy_fixture(tmp_path, VALID_FIXTURE)
    state = _load_state(bridge, target)
    pre_reload_staged = copy.deepcopy(state.staged_exhibits)
    pre_reload_current = copy.deepcopy(state.current_exhibits)

    # Stage a meaningful change that must NOT survive a reload.
    state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "this should be discarded",
            "pose": {"x": 5.0, "y": 5.0},
        },
    )
    state.stage_create(
        {
            "id": "exhibit_should_not_survive",
            "frame": "map",
            "label": "should be discarded",
            "pose": {"x": 0.0, "y": 0.0},
        },
    )
    assert state.is_dirty()

    result = bridge.reload(state)
    assert result.success is True
    assert result.file_reloaded is True
    assert result.errors == []

    # The staged list is restored from disk, not from the prior staged.
    assert state.staged_exhibits == pre_reload_staged
    assert state.current_exhibits == pre_reload_current
    assert state.is_dirty() is False
    assert state.has_conflict() is False
    assert state.selected_exhibit_id is None
    assert state.selected_annotation_index is None


def test_reload_without_loaded_file(tmp_path: Path, bridge: WriteBridge) -> None:
    state = AnnotationState()
    result = bridge.reload(state)
    assert result.success is False
    assert result.file_reloaded is False
    assert result.errors


def test_save_without_loaded_file(tmp_path: Path, bridge: WriteBridge) -> None:
    state = AnnotationState()
    result = bridge.save(state)
    assert result.success is False
    assert result.file_written is False
    assert result.errors


# ---------------------------------------------------------------------------
# Cross-validation: validator is actually invoked
# ---------------------------------------------------------------------------


def test_save_calls_validator_on_every_run(
    tmp_path: Path, monkeypatch, bridge: WriteBridge
) -> None:
    """Bridge must call validate_semantic_map_file before commit.

    We monkeypatch the validator to record how many times it was
    called and what arguments it saw.
    """
    calls = []

    def fake_validate(path, schema_path=None):
        calls.append((Path(path), Path(schema_path) if schema_path else None))
        return validate_semantic_map_file(path, schema_path)

    monkeypatch.setattr(
        "museum_pointing_selector_gui.write_bridge.validate_semantic_map_file",
        fake_validate,
    )

    target = _copy_fixture(tmp_path, VALID_FIXTURE)
    state = _load_state(bridge, target)
    state.stage_update(
        "exhibit_alpha",
        {
            "id": "exhibit_alpha",
            "frame": "map",
            "label": "edited",
            "pose": {"x": 0.5, "y": 0.5},
        },
    )

    result = bridge.save(state)
    assert result.success is True
    assert len(calls) == 1
    called_path, called_schema = calls[0]
    # Validator was called on the temp file, not the target.
    assert called_path != target
    assert called_path.parent == target.parent
    assert called_path.name.endswith(".yaml")
    # Schema path is forwarded.
    assert called_schema == SCHEMA_PATH_RESOLVED
