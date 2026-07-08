"""Tests for museum_pointing_selector.annotation_loader.

These tests deliberately do not require a ROS runtime. They exercise:

  * the happy path: a valid semantic_map.yaml produces annotations in
    declaration order with the expected typed fields,
  * the three operator-author error fixtures shipped with the package
    (duplicate_id, bad_frame, out_of_bounds): each must surface as a
    :class:`SemanticMapError` raised by :func:`load_annotations`,
  * extra defensive coverage for: missing pose/region, NaN/Inf, and
    non-string required fields.

The fixtures and the sample ``semantic_map.yaml`` live next to the
package source. We resolve their absolute paths via
``importlib.resources``-style constants so the tests do not depend on
the current working directory.
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path
from textwrap import dedent

import pytest

# Make the package importable when pytest is invoked from a checkout
# without the colcon install overlay. The install overlay (source
# envs.sh) is the supported path, but this guard keeps the tests
# runnable in isolation.
_PKG_SRC = Path(__file__).resolve().parents[1] / "museum_pointing_selector"
if str(_PKG_SRC.parent) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC.parent))

from museum_pointing_selector.annotation_loader import (  # noqa: E402
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
    load_annotations,
)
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

_FIXTURE_DUPLICATE = _CONFIG_DIR / "fixtures" / "duplicate_id.yaml"
_FIXTURE_BAD_FRAME = _CONFIG_DIR / "fixtures" / "bad_frame.yaml"
_FIXTURE_OUT_OF_BOUNDS = _CONFIG_DIR / "fixtures" / "out_of_bounds.yaml"


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------


@pytest.fixture()
def tmp_semantic_map(tmp_path: Path):
    """Factory that writes an ad-hoc semantic map to a temp file.

    Returns a callable that accepts the full YAML body as a string and
    returns the resulting :class:`Path`.
    """

    def _write(body: str) -> Path:
        target = tmp_path / "semantic_map.yaml"
        target.write_text(dedent(body), encoding="utf-8")
        return target

    return _write


# ---------------------------------------------------------------------------
# Happy path
# ---------------------------------------------------------------------------


def test_load_annotations_sample_returns_typed_records() -> None:
    """The shipped sample semantic_map.yaml must load into typed
    ``ExhibitAnnotation`` records in declaration order.

    This is the primary evidence the loader works for the real,
    operator-authored exhibit file.
    """
    assert _SAMPLE_SEMANTIC_MAP.is_file(), (
        f"sample semantic_map missing at {_SAMPLE_SEMANTIC_MAP}"
    )
    assert _SAMPLE_SCHEMA.is_file(), (
        f"sample schema missing at {_SAMPLE_SCHEMA}"
    )

    exhibits = load_annotations(_SAMPLE_SEMANTIC_MAP, _SAMPLE_SCHEMA)

    # Declaration order is preserved end-to-end.
    assert [e.id for e in exhibits] == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]

    # Every record is the public dataclass type.
    assert all(isinstance(e, ExhibitAnnotation) for e in exhibits)

    sword = exhibits[0]
    assert sword.id == "exhibit_001"
    assert sword.frame == "map"
    assert sword.label == "越王勾践剑展柜"
    assert sword.pose == ExhibitPose(
        x=0.40999999999999925,
        y=-1.7899999999999991,
        yaw=None,
    )
    assert sword.region == ExhibitRegion(
        x_min=-0.009999999999999787,
        y_min=-2.3499999999999988,
        x_max=0.6699999999999999,
        y_max=-1.5699999999999994,
    )
    assert "exhibit_001" in sword.aliases
    # Free-form metadata is preserved.
    assert sword.metadata.get("category") == "bronze_weapon"
    assert sword.metadata.get("weight_kg") == 0.875

    golden = exhibits[1]
    assert golden.id == "exhibit_002"
    assert golden.frame == "map"
    assert golden.pose == ExhibitPose(
        x=0.6299999999999999,
        y=0.5500000000000007,
        yaw=None,
    )
    assert golden.region == ExhibitRegion(
        x_min=0.4300000000000006,
        y_min=0.23000000000000043,
        x_max=0.8899999999999997,
        y_max=0.8699999999999992,
    )
    assert "三星堆金面铜人像" in golden.aliases

    # Third exhibit: exhibit_003 has pose + region.
    ding = exhibits[2]
    assert ding.id == "exhibit_003"
    assert ding.pose == ExhibitPose(
        x=-0.29000000000000004,
        y=0.6900000000000013,
        yaw=None,
    )
    assert ding.region == ExhibitRegion(
        x_min=-0.5700000000000003,
        y_min=0.41000000000000014,
        x_max=0.09000000000000075,
        y_max=0.9700000000000006,
    )


def test_load_annotations_schema_path_optional() -> None:
    """``schema_path=None`` must fall back to validator defaults and
    still load the sample file (the defaults match the shipped
    schema)."""
    exhibits = load_annotations(_SAMPLE_SEMANTIC_MAP, schema_path=None)
    assert [e.id for e in exhibits] == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]


def test_load_annotations_pose_only_optional_yaw() -> None:
    """A pose without yaw must yield ``ExhibitPose(yaw=None)``."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: no_yaw
            frame: map
            label: No yaw exhibit
            pose:
              x: 0.0
              y: 0.0
        """
    target = _PKG_ROOT / "test" / "_tmp_no_yaw.yaml"
    try:
        target.write_text(dedent(body), encoding="utf-8")
        exhibits = load_annotations(target)
        assert len(exhibits) == 1
        assert exhibits[0].pose == ExhibitPose(x=0.0, y=0.0, yaw=None)
        assert exhibits[0].region is None
    finally:
        if target.exists():
            target.unlink()


def test_load_annotations_empty_exhibits_returns_empty_list() -> None:
    """An exhibits-list of length zero is legal and must yield ``[]``."""
    body = """
        schema_version: "1.0.0"
        exhibits: []
        """
    target = _PKG_ROOT / "test" / "_tmp_empty.yaml"
    try:
        target.write_text(dedent(body), encoding="utf-8")
        exhibits = load_annotations(target)
        assert exhibits == []
    finally:
        if target.exists():
            target.unlink()


# ---------------------------------------------------------------------------
# Rejection of the three operator-author fixtures
# ---------------------------------------------------------------------------


def test_load_annotations_rejects_duplicate_id_fixture() -> None:
    """``fixtures/duplicate_id.yaml`` must raise ``SemanticMapError``
    mentioning the duplicate id and never produce annotations."""
    assert _FIXTURE_DUPLICATE.is_file()
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(_FIXTURE_DUPLICATE)
    msg = str(excinfo.value)
    # Validator error lines are prefixed with ``[error] `` (or are
    # plain ``exhibits[i]...`` strings). The duplicate-id line must
    # be in the message.
    assert "duplicate" in msg
    assert "exhibit_001" in msg


def test_load_annotations_rejects_bad_frame_fixture() -> None:
    """``fixtures/bad_frame.yaml`` must raise ``SemanticMapError``
    naming the offending frame and never produce annotations."""
    assert _FIXTURE_BAD_FRAME.is_file()
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(_FIXTURE_BAD_FRAME)
    msg = str(excinfo.value)
    # Both bad frames must be reported by the validator.
    assert "marshmallow_land" in msg
    assert "allowed_frames" in msg


def test_load_annotations_rejects_out_of_bounds_fixture() -> None:
    """``fixtures/out_of_bounds.yaml`` must raise ``SemanticMapError``
    mentioning the out-of-bounds coordinates and the NaN."""
    assert _FIXTURE_OUT_OF_BOUNDS.is_file()
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(_FIXTURE_OUT_OF_BOUNDS)
    msg = str(excinfo.value)
    # The first exhibit has a wildly out-of-bounds pose.x.
    assert "out of bounds" in msg
    # The third exhibit has a NaN pose.x; the validator rejects it as
    # "not a finite number".
    assert "finite" in msg


# ---------------------------------------------------------------------------
# Defensive coverage: missing pose/region, NaN/Inf, non-string required fields
# ---------------------------------------------------------------------------


def test_load_annotations_rejects_entry_with_neither_pose_nor_region(
    tmp_semantic_map,
) -> None:
    """A valid id/frame/label that declares *neither* pose nor region
    must fail the validator's R7 rule."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: lonely
            frame: map
            label: No geometry
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    assert "at least one of" in str(excinfo.value)


def test_load_annotations_rejects_nan_pose(tmp_semantic_map) -> None:
    """A pose with NaN x must be rejected (R10 finite_numbers)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: nan_pose
            frame: map
            label: NaN pose
            pose:
              x: .nan
              y: 0.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    msg = str(excinfo.value)
    assert "finite" in msg


def test_load_annotations_rejects_inf_pose(tmp_semantic_map) -> None:
    """A pose with Inf y must be rejected (R10 finite_numbers)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: inf_pose
            frame: map
            label: Inf pose
            pose:
              x: 0.0
              y: .inf
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    assert "finite" in str(excinfo.value)


def test_load_annotations_rejects_region_inverted_x(tmp_semantic_map) -> None:
    """A region with x_min > x_max must be rejected (R9 region shape)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: bad_region
            frame: map
            label: Inverted region
            region:
              x_min:  1.0
              y_min: -1.0
              x_max: -1.0
              y_max:  1.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    assert "x_min" in str(excinfo.value)


def test_load_annotations_rejects_out_of_bounds_x(tmp_semantic_map) -> None:
    """A pose whose x is way past the configured bounds must be
    rejected (R11 within_bounds)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: oob
            frame: map
            label: Out of bounds
            pose:
              x: 100.0
              y: 0.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    assert "out of bounds" in str(excinfo.value)


def test_load_annotations_rejects_non_string_id(tmp_semantic_map) -> None:
    """An integer id must be rejected (R3 required string field)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: 42
            frame: map
            label: Integer id
            pose:
              x: 0.0
              y: 0.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    msg = str(excinfo.value)
    assert "id" in msg
    assert "non-empty string" in msg


def test_load_annotations_rejects_missing_field(tmp_semantic_map) -> None:
    """A label missing entirely must be rejected (R3)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: missing_label
            frame: map
            pose:
              x: 0.0
              y: 0.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    assert "label" in str(excinfo.value)


def test_load_annotations_rejects_bad_frame_inline(tmp_semantic_map) -> None:
    """A frame value not in ``allowed_frames`` must be rejected (R6)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: bad_frame_entry
            frame: marshmallow_land
            label: Bad frame
            pose:
              x: 0.0
              y: 0.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    msg = str(excinfo.value)
    assert "marshmallow_land" in msg
    assert "allowed_frames" in msg


def test_load_annotations_rejects_duplicate_id_inline(tmp_semantic_map) -> None:
    """Two entries with the same id must be rejected (R4)."""
    body = """
        schema_version: "1.0.0"
        exhibits:
          - id: dup_id
            frame: map
            label: First
            pose:
              x: 0.0
              y: 0.0
          - id: dup_id
            frame: map
            label: Second
            pose:
              x: 1.0
              y: 1.0
        """
    target = tmp_semantic_map(body)
    with pytest.raises(SemanticMapError) as excinfo:
        load_annotations(target)
    assert "duplicate" in str(excinfo.value)


def test_load_annotations_propagates_semantic_map_error_type() -> None:
    """``SemanticMapError`` is a ``ValueError`` subclass so callers
    can catch it broadly or narrowly. The loader must propagate the
    exact validator type, not a wrapper."""
    assert issubclass(SemanticMapError, ValueError)

    with pytest.raises(SemanticMapError):
        load_annotations(_FIXTURE_DUPLICATE)
    with pytest.raises(ValueError):
        load_annotations(_FIXTURE_DUPLICATE)
