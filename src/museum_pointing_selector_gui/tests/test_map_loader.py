"""Pure-logic tests for ``museum_pointing_selector_gui.map_loader``.

The :mod:`museum_pointing_selector_gui.map_loader` module owns three
related concerns that the rest of the GUI builds on top of:

* :func:`load_map_metadata` - parses ``museum_map.yaml`` and returns
  a typed :class:`MapMetadata` carrying the image path, the
  resolution, the world-frame origin and the optional mode/negate/
  threshold fields.
* :func:`resolve_image_path` - applies the ROS 2 rule that the
  ``image`` field is a path relative to the directory containing
  the YAML, returning the absolute path on disk.
* :func:`read_pgm_dimensions` - reads only the ``P5``/``P6`` header
  of the map image and returns ``(width, height, maxval)``.

This file covers both the happy path and the explicit failure
modes called out in the module's docstring. The coordinate
transforms (``world_to_pixel`` / ``pixel_to_world``) live in
``test_geometry_helpers.py`` so the round-trip evidence is in one
place.

All tests are deterministic and do not require a display, a running
ROS stack, or any GUI toolkit.
"""

from __future__ import annotations

import math
import textwrap
from pathlib import Path
from typing import List

import pytest

from museum_pointing_selector_gui.map_loader import (
    MapLoaderError,
    MapMetadata,
    load_map_metadata,
    read_pgm_dimensions,
    resolve_image_path,
)


# ---------------------------------------------------------------------------
# Path constants and fixtures
# ---------------------------------------------------------------------------


# The real museum map shipped with the project. Used by the happy-path
# tests so the loader is exercised against a realistic file rather
# than a synthetic one.
_REPO_ROOT = Path("/root/robot_ws")
_REAL_MAP_YAML: Path = (
    _REPO_ROOT / "src" / "originbot_navigation" / "maps" / "museum_map.yaml"
)
_REAL_MAP_PGM: Path = (
    _REPO_ROOT / "src" / "originbot_navigation" / "maps" / "museum_map.pgm"
)


@pytest.fixture()
def map_yaml_dir(tmp_path: Path) -> Path:
    """Return a fresh empty directory for synthesized map YAMLs.

    The directory is *guaranteed* to be empty so resolve_image_path's
    "image not found" failure path can be exercised without
    contaminating the workspace.
    """
    return tmp_path


def _write_yaml(path: Path, body: str) -> Path:
    """Write a stripped, dedented YAML body to ``path`` and return it."""
    path.write_text(textwrap.dedent(body), encoding="utf-8")
    return path


def _write_minimal_pgm(path: Path, width: int = 4, height: int = 3) -> Path:
    """Write a minimal but valid P5 PGM header + a single pixel byte.

    The body is intentionally tiny; :func:`read_pgm_dimensions` only
    inspects the header.
    """
    path.write_bytes(
        b"P5\n"
        + f"# tiny test PGM\n".encode("ascii")
        + f"{width} {height}\n".encode("ascii")
        + b"255\n"
        + b"\x00"
    )
    return path


# ---------------------------------------------------------------------------
# load_map_metadata - happy path
# ---------------------------------------------------------------------------


def test_load_map_metadata_real_museum_map() -> None:
    """The shipped ``museum_map.yaml`` must load into a typed record.

    The values are taken from the file on disk and are the
    authoritative constants for the museum map:

    * ``resolution = 0.05`` m/px
    * ``origin = [-6.65, -8.20, 0.0]``
    * ``mode = trinary``, ``negate = 0``
    * thresholds ``0.65`` / ``0.25``
    """
    assert _REAL_MAP_YAML.is_file(), (
        f"museum_map.yaml missing at {_REAL_MAP_YAML}"
    )
    metadata = load_map_metadata(_REAL_MAP_YAML)

    assert isinstance(metadata, MapMetadata)
    assert metadata.image == "museum_map.pgm"
    assert metadata.resolution == pytest.approx(0.05)
    assert metadata.origin == pytest.approx((-6.65, -8.20, 0.0))
    assert metadata.mode == "trinary"
    assert metadata.negate == 0
    assert metadata.occupied_thresh == pytest.approx(0.65)
    assert metadata.free_thresh == pytest.approx(0.25)

    # Raw doc is preserved verbatim for diagnostics.
    assert isinstance(metadata.raw, dict)
    assert metadata.raw["image"] == "museum_map.pgm"


def test_load_map_metadata_accepts_2_element_origin(tmp_path: Path) -> None:
    """A 2-element ``[x, y]`` origin must be promoted to ``(x, y, 0.0)``."""
    yaml_path = _write_yaml(
        tmp_path / "map.yaml",
        """
            image: dummy.pgm
            resolution: 0.10
            origin: [-1.0, -2.0]
        """,
    )
    metadata = load_map_metadata(yaml_path)
    assert metadata.origin == pytest.approx((-1.0, -2.0, 0.0))


def test_load_map_metadata_preserves_zero_yaw_in_3_element_origin(
    tmp_path: Path,
) -> None:
    """A 3-element origin with an explicit ``0.0`` yaw must keep it."""
    yaml_path = _write_yaml(
        tmp_path / "map.yaml",
        """
            image: dummy.pgm
            resolution: 0.10
            origin: [0.0, 0.0, 1.5707963]
        """,
    )
    metadata = load_map_metadata(yaml_path)
    assert metadata.origin[2] == pytest.approx(1.5707963)


# ---------------------------------------------------------------------------
# load_map_metadata - failure paths
# ---------------------------------------------------------------------------


def test_load_map_metadata_rejects_missing_file(tmp_path: Path) -> None:
    """A non-existent YAML must raise ``MapLoaderError`` (a ValueError)."""
    missing = tmp_path / "no_such_map.yaml"
    assert not missing.exists()
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(missing)
    assert "not found" in str(excinfo.value)
    # MapLoaderError is a ValueError subclass for broad catchers.
    assert isinstance(excinfo.value, ValueError)


def test_load_map_metadata_rejects_unparseable_yaml(tmp_path: Path) -> None:
    """A YAML file with a syntax error must surface as MapLoaderError."""
    bad = tmp_path / "bad.yaml"
    bad.write_text("image: [\nresolution: 0.1\n", encoding="utf-8")
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "YAML parse error" in str(excinfo.value)


def test_load_map_metadata_rejects_non_dict_top_level(tmp_path: Path) -> None:
    """A top-level list/scalar must be rejected."""
    bad = tmp_path / "list.yaml"
    bad.write_text("- 1\n- 2\n- 3\n", encoding="utf-8")
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "top-level" in str(excinfo.value)


def test_load_map_metadata_rejects_missing_image(tmp_path: Path) -> None:
    """A YAML without the ``image`` field must be rejected."""
    bad = _write_yaml(
        tmp_path / "no_image.yaml",
        """
            resolution: 0.05
            origin: [0.0, 0.0, 0.0]
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "image" in str(excinfo.value)


def test_load_map_metadata_rejects_non_string_image(tmp_path: Path) -> None:
    """A non-string ``image`` value must be rejected."""
    bad = _write_yaml(
        tmp_path / "image_int.yaml",
        """
            image: 42
            resolution: 0.05
            origin: [0.0, 0.0, 0.0]
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "image" in str(excinfo.value)


def test_load_map_metadata_rejects_zero_resolution(tmp_path: Path) -> None:
    """``resolution <= 0`` is nonsensical and must be rejected."""
    bad = _write_yaml(
        tmp_path / "zero_res.yaml",
        """
            image: dummy.pgm
            resolution: 0
            origin: [0.0, 0.0, 0.0]
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "resolution" in str(excinfo.value)


def test_load_map_metadata_rejects_bad_origin_length(tmp_path: Path) -> None:
    """An origin with 1 or 4+ elements must be rejected."""
    bad = _write_yaml(
        tmp_path / "bad_origin.yaml",
        """
            image: dummy.pgm
            resolution: 0.05
            origin: [0.0]
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "origin" in str(excinfo.value)


def test_load_map_metadata_rejects_non_finite_origin(tmp_path: Path) -> None:
    """A NaN origin component must be rejected as non-finite."""
    bad = _write_yaml(
        tmp_path / "nan_origin.yaml",
        """
            image: dummy.pgm
            resolution: 0.05
            origin: [.nan, 0.0, 0.0]
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "finite" in str(excinfo.value)


def test_load_map_metadata_rejects_bad_negate(tmp_path: Path) -> None:
    """``negate`` outside ``{0, 1}`` must be rejected."""
    bad = _write_yaml(
        tmp_path / "bad_negate.yaml",
        """
            image: dummy.pgm
            resolution: 0.05
            origin: [0.0, 0.0, 0.0]
            negate: 2
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        load_map_metadata(bad)
    assert "negate" in str(excinfo.value)


# ---------------------------------------------------------------------------
# resolve_image_path - happy + failure
# ---------------------------------------------------------------------------


def test_resolve_image_path_happy(tmp_path: Path) -> None:
    """An existing image next to the YAML resolves to an absolute Path."""
    _write_yaml(
        tmp_path / "map.yaml",
        """
            image: mymap.pgm
            resolution: 0.05
            origin: [0.0, 0.0, 0.0]
        """,
    )
    image = tmp_path / "mymap.pgm"
    image.write_bytes(b"P5\n2 2\n255\n\x00")

    resolved = resolve_image_path(tmp_path / "map.yaml")
    assert resolved == image.resolve()
    assert resolved.is_absolute()


def test_resolve_image_path_relative_uses_yaml_dir(tmp_path: Path) -> None:
    """The relative path is interpreted relative to the YAML's directory."""
    sub = tmp_path / "sub"
    sub.mkdir()
    _write_yaml(
        sub / "map.yaml",
        """
            image: leaf.pgm
            resolution: 0.05
            origin: [0.0, 0.0, 0.0]
        """,
    )
    image = sub / "leaf.pgm"
    image.write_bytes(b"P5\n1 1\n255\n\x00")

    resolved = resolve_image_path(sub / "map.yaml")
    assert resolved == image.resolve()


def test_resolve_image_path_rejects_missing_yaml(tmp_path: Path) -> None:
    """A missing YAML must raise MapLoaderError."""
    with pytest.raises(MapLoaderError) as excinfo:
        resolve_image_path(tmp_path / "no_such.yaml")
    assert "not found" in str(excinfo.value)


def test_resolve_image_path_rejects_missing_image(tmp_path: Path) -> None:
    """An image path that does not exist must raise MapLoaderError."""
    _write_yaml(
        tmp_path / "map.yaml",
        """
            image: never_written.pgm
            resolution: 0.05
            origin: [0.0, 0.0, 0.0]
        """,
    )
    with pytest.raises(MapLoaderError) as excinfo:
        resolve_image_path(tmp_path / "map.yaml")
    msg = str(excinfo.value)
    assert "image file not found" in msg
    assert "never_written.pgm" in msg


# ---------------------------------------------------------------------------
# read_pgm_dimensions - happy + failure
# ---------------------------------------------------------------------------


def test_read_pgm_dimensions_real_museum_map() -> None:
    """The shipped museum map PGM is 262x210 pixels at maxval 255.

    This is the exact dimension printed in the file's header and
    called out in the LAYOUT.md and the semantic_map.yaml comments.
    """
    assert _REAL_MAP_PGM.is_file(), (
        f"museum_map.pgm missing at {_REAL_MAP_PGM}"
    )
    width, height, maxval = read_pgm_dimensions(_REAL_MAP_PGM)
    assert (width, height) == (262, 210)
    assert maxval == 255


def test_read_pgm_dimensions_synthetic_minimal(tmp_path: Path) -> None:
    """A hand-written P5 PGM with a comment must parse cleanly."""
    pgm = _write_minimal_pgm(tmp_path / "tiny.pgm", width=7, height=5)
    assert read_pgm_dimensions(pgm) == (7, 5, 255)


def test_read_pgm_dimensions_rejects_missing_file(tmp_path: Path) -> None:
    """A non-existent PGM path must raise MapLoaderError."""
    with pytest.raises(MapLoaderError) as excinfo:
        read_pgm_dimensions(tmp_path / "no_such.pgm")
    assert "not found" in str(excinfo.value)


def test_read_pgm_dimensions_rejects_bad_magic(tmp_path: Path) -> None:
    """A non-P5/P6 magic byte must be rejected."""
    bad = tmp_path / "bad.pgm"
    bad.write_bytes(b"P2\n2 2\n255\n0 0 0 0\n")
    with pytest.raises(MapLoaderError) as excinfo:
        read_pgm_dimensions(bad)
    assert "P5" in str(excinfo.value) or "P6" in str(excinfo.value)


def test_read_pgm_dimensions_rejects_truncated_header(tmp_path: Path) -> None:
    """A PGM that ends before width/height/maxval must be rejected."""
    bad = tmp_path / "truncated.pgm"
    bad.write_bytes(b"P5\n10\n")  # only magic + width
    with pytest.raises(MapLoaderError) as excinfo:
        read_pgm_dimensions(bad)
    assert "truncated" in str(excinfo.value)


def test_read_pgm_dimensions_rejects_non_positive(tmp_path: Path) -> None:
    """Width or height of zero must be rejected."""
    bad = tmp_path / "zero.pgm"
    bad.write_bytes(b"P5\n0 2\n255\n\x00")
    with pytest.raises(MapLoaderError) as excinfo:
        read_pgm_dimensions(bad)
    assert "positive" in str(excinfo.value)


def test_read_pgm_dimensions_rejects_empty_file(tmp_path: Path) -> None:
    """A zero-byte file must be rejected with a clear message."""
    bad = tmp_path / "empty.pgm"
    bad.write_bytes(b"")
    with pytest.raises(MapLoaderError) as excinfo:
        read_pgm_dimensions(bad)
    assert "empty" in str(excinfo.value)
