"""Tests for the operator annotation script.

The script lives at ``/root/robot_ws/scripts/museum_pointing_annotate.py``
and is the v1 sanctioned way to edit the semantic map. These tests
exercise the public Python API (:func:`capture_entry`,
:func:`drop_entry`, :func:`list_entries`) and one CLI smoke test that
verifies the argparse wiring.

Test matrix (matches the task spec):

  1. ``capture`` creates a new entry.
  2. ``capture`` updates an existing entry without duplicating.
  3. ``drop`` removes the entry.
  4. ``list`` returns entries in declaration order.
  5. invalid input (out-of-bounds, bad id) is rejected
     deterministically.

Plus a small set of defensive coverage:

  * the frame is fixed to ``map`` regardless of input,
  * updates preserve the original label / description / aliases,
  * the file is not modified when validation fails,
  * the CLI exits 0 on success and non-zero on bad input,
  * atomic-write invariants: a temp file does not survive a successful
    write, and the temp file is cleaned up on a failed write.
"""

from __future__ import annotations

import importlib.util
import shutil
import subprocess
import sys
from pathlib import Path
from textwrap import dedent

import pytest
import yaml

# The conftest at this level already puts the package source on
# sys.path. We additionally load the script by file path so the tests
# exercise the exact same module the operator invokes.
_SCRIPT_PATH = Path("/root/robot_ws/scripts/museum_pointing_annotate.py")
assert _SCRIPT_PATH.is_file(), f"script not found at {_SCRIPT_PATH}"

_spec = importlib.util.spec_from_file_location(
    "museum_pointing_annotate", str(_SCRIPT_PATH)
)
annotate = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(annotate)  # type: ignore[union-attr]

from museum_pointing_selector.semantic_map_validator import (  # noqa: E402
    SemanticMapError,
)


# ---------------------------------------------------------------------------
# Path constants
# ---------------------------------------------------------------------------

_PKG_ROOT = Path(__file__).resolve().parents[1]
_CONFIG_DIR = _PKG_ROOT / "config"
_SAMPLE_SEMANTIC_MAP = _CONFIG_DIR / "semantic_map.yaml"
_SAMPLE_SCHEMA = _CONFIG_DIR / "semantic_map.schema.yaml"


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------


@pytest.fixture()
def sample_semantic_map(tmp_path: Path) -> Path:
    """Copy the shipped sample semantic-map file to a tmp location.

    Tests can freely mutate the copy. The original sample is left
    untouched so the package source tree is never modified by the
    test run.
    """
    assert _SAMPLE_SEMANTIC_MAP.is_file()
    assert _SAMPLE_SCHEMA.is_file()
    target = tmp_path / "semantic_map.yaml"
    shutil.copy(_SAMPLE_SEMANTIC_MAP, target)
    return target


@pytest.fixture()
def sample_schema() -> Path:
    return _SAMPLE_SCHEMA


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _read_yaml(path: Path):
    with path.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


# ---------------------------------------------------------------------------
# Required test 1: capture creates a new entry
# ---------------------------------------------------------------------------


def test_capture_creates_new_entry(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """``capture_entry`` adds a brand-new exhibit and persists it
    atomically. The new entry is appended at the end of the exhibits
    list (declaration order preserved). The pre-existing entries are
    untouched.
    """
    # Sanity: starting state matches the shipped sample.
    initial = _read_yaml(sample_semantic_map)
    initial_ids = [e["id"] for e in initial["exhibits"]]
    assert initial_ids == [
    "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]

    new_entry = annotate.capture_entry(
        exhibit_id="exhibit_004",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 0.5, "y": 1.5, "yaw": 0.0},
        label="新展品",
    )

    # The returned dict reflects what was written.
    assert new_entry["id"] == "exhibit_004"
    assert new_entry["frame"] == "map"
    assert new_entry["pose"] == {"x": 0.5, "y": 1.5, "yaw": 0.0}
    assert new_entry["label"] == "新展品"

    # The file on disk reflects the change.
    written = _read_yaml(sample_semantic_map)
    written_ids = [e["id"] for e in written["exhibits"]]
    assert written_ids == initial_ids + ["exhibit_004"]
    assert written["exhibits"][-1]["id"] == "exhibit_004"
    assert written["exhibits"][-1]["frame"] == "map"

    # Atomic-write invariant: no temp file left behind.
    tmp_file = sample_semantic_map.with_suffix(".yaml.tmp")
    assert not tmp_file.exists(), (
        f"atomic-write left temp file behind at {tmp_file}"
    )


# ---------------------------------------------------------------------------
# Required test 2: capture updates an existing entry without duplicating
# ---------------------------------------------------------------------------


def test_capture_updates_existing_entry_without_duplicating(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """Re-running ``capture_entry`` for an existing id replaces the
    entry in place. The id must appear exactly once and the slot in
    the declaration order is preserved. The pre-existing
    label / description / aliases / metadata are carried through
    unless the caller overrides them.
    """
    # Sanity: capture_001 is currently at index 0.
    initial = _read_yaml(sample_semantic_map)
    assert initial["exhibits"][0]["id"] == "exhibit_001"
    assert initial["exhibits"][0]["pose"]["x"] == pytest.approx(0.40999999999999925)
    assert initial["exhibits"][0]["pose"]["y"] == pytest.approx(-1.7899999999999991)

    # Update with a new pose.
    updated = annotate.capture_entry(
        exhibit_id="exhibit_001",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": -1.5, "y": 0.75, "yaw": 0.1},
    )

    # Returned entry has the new pose and the preserved label/aliases.
    assert updated["id"] == "exhibit_001"
    assert updated["pose"] == {"x": -1.5, "y": 0.75, "yaw": 0.1}
    assert updated["label"] == "越王勾践剑展柜"  # preserved
    assert "exhibit_001" in updated["aliases"]  # preserved

    # File on disk: same id count, slot preserved, new pose.
    written = _read_yaml(sample_semantic_map)
    written_ids = [e["id"] for e in written["exhibits"]]
    assert written_ids == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ], "declaration order must be preserved on update"
    assert len(written_ids) == len(set(written_ids)), "no duplicates"

    # Slot 0 carries the new pose and the preserved region.
    assert written["exhibits"][0]["pose"] == {
        "x": -1.5, "y": 0.75, "yaw": 0.1
    }
    assert written["exhibits"][0]["region"] == initial["exhibits"][0]["region"]


# ---------------------------------------------------------------------------
# Required test 3: drop removes the entry
# ---------------------------------------------------------------------------


def test_drop_removes_entry(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """``drop_entry`` removes the entry with the given id and
    preserves the remaining entries in their original slots."""
    result = annotate.drop_entry(
        exhibit_id="exhibit_002",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
    )
    assert result is True

    written = _read_yaml(sample_semantic_map)
    written_ids = [e["id"] for e in written["exhibits"]]
    assert written_ids == ["exhibit_001", "exhibit_003"]
    # No duplicates.
    assert len(written_ids) == len(set(written_ids))


def test_drop_unknown_id_raises_annotate_error(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """Dropping a non-existent id is an operator error: the script
    must raise ``AnnotateError`` and not touch the file."""
    before = _read_yaml(sample_semantic_map)
    with pytest.raises(annotate.AnnotateError) as excinfo:
        annotate.drop_entry(
            exhibit_id="never_existed",
            semantic_map_path=sample_semantic_map,
            schema_path=sample_schema,
        )
    assert "never_existed" in str(excinfo.value)
    after = _read_yaml(sample_semantic_map)
    assert after == before, "file must not change on a failed drop"


# ---------------------------------------------------------------------------
# Required test 4: list returns entries in declaration order
# ---------------------------------------------------------------------------


def test_list_returns_entries_in_declaration_order(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """``list_entries`` returns the exhibits list in the order they
    appear in the file, both at start-up and after a sequence of
    capture / drop operations."""
    # Initial state.
    initial = annotate.list_entries(
        sample_semantic_map, sample_schema
    )
    assert [e["id"] for e in initial] == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]

    # Append a new entry.
    annotate.capture_entry(
        exhibit_id="exhibit_004",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    after_capture = annotate.list_entries(
        sample_semantic_map, sample_schema
    )
    assert [e["id"] for e in after_capture] == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
        "exhibit_004",
    ]

    # Overwrite an existing entry; slot must be preserved.
    annotate.capture_entry(
        exhibit_id="exhibit_002",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 3.21, "y": -2.51, "yaw": 1.57},
    )
    after_update = annotate.list_entries(
        sample_semantic_map, sample_schema
    )
    assert [e["id"] for e in after_update] == [
    "exhibit_001",
        "exhibit_002",
        "exhibit_003",
        "exhibit_004",
    ]
    assert after_update[1]["pose"] == {"x": 3.21, "y": -2.51, "yaw": 1.57}

    # Drop the appended entry.
    annotate.drop_entry(
        exhibit_id="exhibit_004",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
    )
    after_drop = annotate.list_entries(
        sample_semantic_map, sample_schema
    )
    assert [e["id"] for e in after_drop] == [
    "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]


# ---------------------------------------------------------------------------
# Required test 5: invalid input is rejected deterministically
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "exhibit_id,pose,expected_substring",
    [
        # Out-of-bounds x coordinate.
        (
            "oob_pose",
            {"x": 999.0, "y": 0.0},
            "out of bounds",
        ),
        # Out-of-bounds y coordinate.
        (
            "oob_pose_y",
            {"x": 0.0, "y": -999.0},
            "out of bounds",
        ),
        # Bad id pattern: uppercase.
        (
            "Bad-ID",
            {"x": 0.0, "y": 0.0},
            "does not match pattern",
        ),
        # Bad id pattern: contains a hyphen.
        (
            "exhibit-005",
            {"x": 0.0, "y": 0.0},
            "does not match pattern",
        ),
    ],
)
def test_capture_rejects_invalid_input(
    sample_semantic_map: Path,
    sample_schema: Path,
    exhibit_id: str,
    pose: dict,
    expected_substring: str,
) -> None:
    """Out-of-bounds coordinates and ids that violate the schema
    pattern are rejected with a :class:`SemanticMapError` and the
    file on disk is left untouched."""
    before = _read_yaml(sample_semantic_map)
    with pytest.raises(SemanticMapError) as excinfo:
        annotate.capture_entry(
            exhibit_id=exhibit_id,
            semantic_map_path=sample_semantic_map,
            schema_path=sample_schema,
            pose=pose,
        )
    assert expected_substring in str(excinfo.value)
    after = _read_yaml(sample_semantic_map)
    assert after == before, "file must not change on a failed capture"


def test_capture_rejects_when_neither_pose_nor_region_given(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """``capture_entry`` without pose and without region is rejected
    as an operator error (``AnnotateError``) and never reaches the
    validator."""
    before = _read_yaml(sample_semantic_map)
    with pytest.raises(annotate.AnnotateError) as excinfo:
        annotate.capture_entry(
            exhibit_id="exhibit_004",
            semantic_map_path=sample_semantic_map,
            schema_path=sample_schema,
        )
    assert "pose" in str(excinfo.value) and "region" in str(excinfo.value)
    after = _read_yaml(sample_semantic_map)
    assert after == before, "file must not change on a failed capture"


# ---------------------------------------------------------------------------
# Defensive coverage
# ---------------------------------------------------------------------------


def test_capture_frame_is_fixed_to_map(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """The v1 frame is fixed to ``map``. Even if the caller-side API
    does not expose a frame argument, the written entry must carry
    ``frame: map`` regardless of any prior value."""
    new_entry = annotate.capture_entry(
        exhibit_id="exhibit_004",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 0.0, "y": 0.0},
    )
    assert new_entry["frame"] == "map"

    written = _read_yaml(sample_semantic_map)
    assert written["exhibits"][-1]["frame"] == "map"


def test_capture_preserves_label_on_update(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """When updating an existing entry, the existing ``label`` is
    preserved if the caller does not pass a new one. This is the
    behaviour the runbook relies on: operators can correct geometry
    without re-typing the human-readable label."""
    annotate.capture_entry(
        exhibit_id="exhibit_002",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    written = _read_yaml(sample_semantic_map)
    assert written["exhibits"][1]["label"] == "三星堆金面铜人像展台"


def test_capture_label_override_replaces_existing_label(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """When the caller passes a new ``label`` on update, it replaces
    the existing value (no silent preserve)."""
    annotate.capture_entry(
        exhibit_id="exhibit_002",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 0.0, "y": 0.0, "yaw": 0.0},
        label="explicit override",
    )
    written = _read_yaml(sample_semantic_map)
    assert written["exhibits"][1]["label"] == "explicit override"


def test_capture_works_when_target_file_does_not_exist(
    tmp_path: Path, sample_schema: Path
) -> None:
    """First-time capture on a fresh workspace (no semantic-map file
    yet) creates a valid doc with the new entry as the only
    exhibit. The file is written atomically."""
    target = tmp_path / "semantic_map.yaml"
    assert not target.exists()

    new_entry = annotate.capture_entry(
        exhibit_id="exhibit_004",
        semantic_map_path=target,
        schema_path=sample_schema,
        pose={"x": 0.0, "y": 0.0},
    )
    assert new_entry["id"] == "exhibit_004"

    assert target.is_file()
    written = _read_yaml(target)
    assert [e["id"] for e in written["exhibits"]] == ["exhibit_004"]
    assert written["exhibits"][0]["frame"] == "map"

    # No temp file left behind.
    assert not (tmp_path / "semantic_map.yaml.tmp").exists()


def test_capture_uses_atomic_write(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """A successful write must not leave the temp file behind. The
    ``.tmp`` companion must only exist transiently.
    """
    tmp_file = sample_semantic_map.with_suffix(".yaml.tmp")
    annotate.capture_entry(
        exhibit_id="exhibit_004",
        semantic_map_path=sample_semantic_map,
        schema_path=sample_schema,
        pose={"x": 0.0, "y": 0.0},
    )
    assert not tmp_file.exists()


# ---------------------------------------------------------------------------
# CLI smoke test
# ---------------------------------------------------------------------------


def test_cli_list_subcommand_prints_entries(
    sample_semantic_map: Path, sample_schema: Path, tmp_path: Path
) -> None:
    """The CLI exits 0 on ``list`` and prints one line per entry in
    declaration order. Uses the absolute script path so the test is
    independent of the operator's CWD."""
    result = subprocess.run(
        [
            sys.executable,
            str(_SCRIPT_PATH),
            "--semantic-map", str(sample_semantic_map),
            "--schema", str(sample_schema),
            "list",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, (
        f"list failed: stdout={result.stdout!r} stderr={result.stderr!r}"
    )
    lines = [ln for ln in result.stdout.splitlines() if ln.strip()]
    assert len(lines) == 3
    assert "exhibit_001" in lines[0]
    assert "exhibit_002" in lines[1]
    assert "exhibit_003" in lines[2]


def test_cli_capture_then_drop(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """End-to-end: the CLI capture / drop subcommands exit 0 and
    mutate the on-disk file in the expected way."""
    capture = subprocess.run(
        [
            sys.executable,
            str(_SCRIPT_PATH),
            "--semantic-map", str(sample_semantic_map),
            "--schema", str(sample_schema),
            "capture",
            "--exhibit-id", "exhibit_004",
            "--pose", "0.0", "0.0", "0.0",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert capture.returncode == 0, capture.stderr
    assert "captured" in capture.stdout

    written = _read_yaml(sample_semantic_map)
    assert written["exhibits"][-1]["id"] == "exhibit_004"

    drop = subprocess.run(
        [
            sys.executable,
            str(_SCRIPT_PATH),
            "--semantic-map", str(sample_semantic_map),
            "--schema", str(sample_schema),
            "drop",
            "--exhibit-id", "exhibit_004",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert drop.returncode == 0, drop.stderr
    assert "dropped" in drop.stdout

    after = _read_yaml(sample_semantic_map)
    assert [e["id"] for e in after["exhibits"]] == [
    "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]


def test_cli_capture_rejects_out_of_bounds(
    sample_semantic_map: Path, sample_schema: Path
) -> None:
    """The CLI exits non-zero with a useful stderr message when the
    pose is out of bounds, and the file is unchanged."""
    before = _read_yaml(sample_semantic_map)
    result = subprocess.run(
        [
            sys.executable,
            str(_SCRIPT_PATH),
            "--semantic-map", str(sample_semantic_map),
            "--schema", str(sample_schema),
            "capture",
            "--exhibit-id", "oob_test",
            "--pose", "999.0", "0.0", "0.0",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode != 0
    assert "out of bounds" in result.stderr
    after = _read_yaml(sample_semantic_map)
    assert after == before
