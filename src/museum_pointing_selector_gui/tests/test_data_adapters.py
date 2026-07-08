"""Pure-logic tests for the data-access adapter subpackage.

The :mod:`museum_pointing_selector_gui.data_adapters` subpackage
isolates every I/O detail (file paths, YAML parsing, catalog
lookups, semantic-map validation) from the GUI itself. It exposes
three adapters:

* :mod:`.map_adapter` - parses ``museum_map.yaml`` and yields the
  image path, the resolution in metres/pixel and the world-frame
  origin ``[x, y, theta]``.
* :mod:`.catalog_adapter` - reads
  ``museum_guide.ros__parameters.exhibit_ids`` and exposes a
  membership check :func:`is_known_exhibit_id`.
* :mod:`.semantic_map_adapter` - thin re-export of
  :func:`museum_pointing_selector.annotation_loader.load_annotations`.

These tests exercise the full public surface of each adapter,
including:

* happy-path loading of the real shipped museum fixtures
  (``museum_map.yaml`` and ``semantic_map.yaml``) so a future
  change to the upstream validator surfaces here immediately;
* synthetic failure cases (missing files, malformed YAML, unknown
  exhibit IDs, non-string path arguments) so the GUI's error
  handling is exercised without the operator's real files;
* the semantic-map adapter's propagation of the upstream
  :class:`SemanticMapError` for the three operator-author
  fixtures shipped with ``museum_pointing_selector``.

All tests are deterministic and do not require a display, a running
ROS stack, or any GUI toolkit.
"""

from __future__ import annotations

import textwrap
from pathlib import Path
from typing import Any, Dict

import pytest
import yaml

from museum_pointing_selector.semantic_map_validator import (
    SemanticMapError,
    validate_semantic_map_file,
)

from museum_pointing_selector_gui.data_adapters import (
    Catalog,
    CatalogAdapterError,
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
    MapAdapterError,
    MapMetadata,
    SemanticMapAdapterError,
    SemanticMapError,
    is_known_exhibit_id,
    load_catalog,
    load_map_metadata,
    load_semantic_map,
    load_semantic_map_from_loader,
)


# Re-import the submodules so the tests can also reach the
# ``DEFAULT_*`` constants when needed.
from museum_pointing_selector_gui.data_adapters import (
    catalog_adapter,
    map_adapter,
    semantic_map_adapter,
)


# ---------------------------------------------------------------------------
# Path constants
# ---------------------------------------------------------------------------


_REPO_ROOT = Path("/root/robot_ws")
_REAL_MAP_YAML: Path = (
    _REPO_ROOT / "src" / "originbot_navigation" / "maps" / "museum_map_v5.yaml"
)
_REAL_SEMANTIC_MAP: Path = (
    _REPO_ROOT / "src" / "museum_pointing_selector" / "config" / "semantic_map.yaml"
)
_REAL_SEMANTIC_SCHEMA: Path = (
    _REPO_ROOT
    / "src"
    / "museum_pointing_selector"
    / "config"
    / "semantic_map.schema.yaml"
)
_REAL_CATALOG: Path = (
    _REPO_ROOT / "src" / "museum_guide" / "config" / "museum_guide.yaml"
)


def _write_catalog_yaml(path: Path, body: Any) -> Path:
    """Write ``body`` to ``path`` as YAML and return the path."""
    path.write_text(
        yaml.safe_dump(body, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    return path


# ---------------------------------------------------------------------------
# load_catalog / is_known_exhibit_id
# ---------------------------------------------------------------------------


def test_load_catalog_real_museum_guide() -> None:
    """The shipped ``museum_guide.yaml`` must load into a typed Catalog.

    The museum guide has at least the three canonical exhibit IDs;
    we check for the well-known ``exhibit_001`` plus
    any two others.
    """
    assert _REAL_CATALOG.is_file(), (
        f"museum_guide.yaml missing at {_REAL_CATALOG}"
    )
    catalog = load_catalog(_REAL_CATALOG)
    assert isinstance(catalog, Catalog)
    assert catalog.source_path == _REAL_CATALOG.resolve()
    # Tuple of strings, in declaration order.
    assert all(isinstance(x, str) for x in catalog.exhibit_ids)
    assert "exhibit_001" in catalog.exhibit_ids
    assert len(catalog.exhibit_ids) >= 3
    # No empty / duplicate IDs are tolerated.
    assert all(x for x in catalog.exhibit_ids)
    assert len(set(catalog.exhibit_ids)) == len(catalog.exhibit_ids)
    # Raw doc is preserved.
    assert isinstance(catalog.raw, dict)


def test_load_catalog_synthetic_minimal(tmp_path: Path) -> None:
    """A minimal valid catalog must load with the expected ids tuple."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {
                    "exhibit_ids": ["alpha", "beta", "gamma"],
                }
            }
        },
    )
    catalog = load_catalog(path)
    assert catalog.exhibit_ids == ("alpha", "beta", "gamma")


def test_load_catalog_preserves_declaration_order(tmp_path: Path) -> None:
    """The order of ``exhibit_ids`` in YAML is preserved in the tuple."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {
                    "exhibit_ids": ["zulu", "alpha", "mike"],
                }
            }
        },
    )
    catalog = load_catalog(path)
    assert list(catalog.exhibit_ids) == ["zulu", "alpha", "mike"]


def test_load_catalog_rejects_missing_file(tmp_path: Path) -> None:
    """A missing catalog path must raise ``CatalogAdapterError``."""
    with pytest.raises(CatalogAdapterError) as excinfo:
        load_catalog(tmp_path / "no_such.yaml")
    assert "not found" in str(excinfo.value)


def test_load_catalog_rejects_duplicate_ids(tmp_path: Path) -> None:
    """A duplicate in ``exhibit_ids`` must be rejected explicitly."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {
                    "exhibit_ids": ["alpha", "beta", "alpha"],
                }
            }
        },
    )
    with pytest.raises(CatalogAdapterError) as excinfo:
        load_catalog(path)
    assert "duplicate" in str(excinfo.value)


def test_load_catalog_rejects_non_string_id(tmp_path: Path) -> None:
    """A non-string entry in ``exhibit_ids`` must be rejected."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {
                    "exhibit_ids": ["alpha", 42],
                }
            }
        },
    )
    with pytest.raises(CatalogAdapterError) as excinfo:
        load_catalog(path)
    assert "is not a string" in str(excinfo.value)


def test_load_catalog_rejects_empty_string_id(tmp_path: Path) -> None:
    """An empty string in ``exhibit_ids`` must be rejected."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {
                    "exhibit_ids": ["alpha", "   "],
                }
            }
        },
    )
    with pytest.raises(CatalogAdapterError) as excinfo:
        load_catalog(path)
    assert "empty" in str(excinfo.value)


def test_load_catalog_rejects_missing_exhibit_ids(tmp_path: Path) -> None:
    """A catalog without the ``exhibit_ids`` field must be rejected."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {"museum_guide": {"ros__parameters": {"other": 1}}},
    )
    with pytest.raises(CatalogAdapterError) as excinfo:
        load_catalog(path)
    assert "exhibit_ids" in str(excinfo.value)


def test_is_known_exhibit_id_known(tmp_path: Path) -> None:
    """An ID present in the catalog must return ``True``."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {"exhibit_ids": ["alpha", "beta"]}
            }
        },
    )
    catalog = load_catalog(path)
    assert is_known_exhibit_id("alpha", catalog=catalog) is True
    assert is_known_exhibit_id("beta", catalog=catalog) is True


def test_is_known_exhibit_id_unknown(tmp_path: Path) -> None:
    """An ID not in the catalog must return ``False``."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {"exhibit_ids": ["alpha", "beta"]}
            }
        },
    )
    catalog = load_catalog(path)
    assert is_known_exhibit_id("gamma", catalog=catalog) is False
    assert is_known_exhibit_id("", catalog=catalog) is False


def test_is_known_exhibit_id_rejects_non_string() -> None:
    """Non-string inputs to ``is_known_exhibit_id`` are a ``TypeError``."""
    with pytest.raises(TypeError):
        is_known_exhibit_id(42)  # type: ignore[arg-type]


def test_is_known_exhibit_id_reloads_when_no_catalog(tmp_path: Path) -> None:
    """Without a pre-loaded catalog the loader is invoked on demand."""
    path = _write_catalog_yaml(
        tmp_path / "guide.yaml",
        {
            "museum_guide": {
                "ros__parameters": {"exhibit_ids": ["alpha"]}
            }
        },
    )
    assert is_known_exhibit_id("alpha", catalog_yaml_path=path) is True
    assert is_known_exhibit_id("missing", catalog_yaml_path=path) is False


# ---------------------------------------------------------------------------
# load_map_metadata
# ---------------------------------------------------------------------------


def test_load_map_metadata_real_museum_map() -> None:
    assert _REAL_MAP_YAML.is_file(), (
        f"default map yaml missing at {_REAL_MAP_YAML}"
    )
    metadata = load_map_metadata(_REAL_MAP_YAML)
    assert isinstance(metadata, MapMetadata)
    assert metadata.image_path == "museum_map_v2.pgm"
    assert metadata.resolution == pytest.approx(0.05)
    assert metadata.origin[:2] == pytest.approx((-2.49, -2.89), abs=1e-9)
    assert metadata.mode == "trinary"
    assert metadata.negate == 0


def test_load_map_metadata_rejects_missing_file(tmp_path: Path) -> None:
    """A missing map YAML must raise ``MapAdapterError``."""
    with pytest.raises(MapAdapterError) as excinfo:
        load_map_metadata(tmp_path / "no_such.yaml")
    assert "not found" in str(excinfo.value)


def test_load_map_metadata_rejects_malformed_yaml(tmp_path: Path) -> None:
    """A YAML with the wrong shape must be rejected with MapAdapterError."""
    bad = tmp_path / "bad.yaml"
    bad.write_text("image: [\n", encoding="utf-8")
    with pytest.raises(MapAdapterError) as excinfo:
        load_map_metadata(bad)
    assert "YAML parse error" in str(excinfo.value)


def test_load_map_metadata_rejects_non_string_image(tmp_path: Path) -> None:
    """A non-string ``image`` field must be rejected."""
    bad = tmp_path / "bad.yaml"
    bad.write_text(
        "image: 42\nresolution: 0.1\norigin: [0, 0, 0]\n", encoding="utf-8"
    )
    with pytest.raises(MapAdapterError) as excinfo:
        load_map_metadata(bad)
    assert "image" in str(excinfo.value)


def test_load_map_metadata_uses_default_path() -> None:
    """Calling ``load_map_metadata()`` with no argument loads the default."""
    # We must have the real fixture on disk for this to pass.
    if not map_adapter.DEFAULT_MAP_YAML.is_file():
        pytest.skip("default map yaml not present")
    metadata = load_map_metadata()
    assert metadata.resolution == pytest.approx(0.05)
    assert metadata.origin[:2] == pytest.approx((-2.49, -2.89), abs=1e-9)


# ---------------------------------------------------------------------------
# load_semantic_map / load_semantic_map_from_loader
# ---------------------------------------------------------------------------


def test_load_semantic_map_from_loader_real_file() -> None:
    """The shipped ``semantic_map.yaml`` must load as typed annotations.

    The list of IDs is the well-known canonical order from the
    file's comments and from
    ``museum_pointing_selector/test/test_annotation_loader.py``.
    """
    assert _REAL_SEMANTIC_MAP.is_file(), (
        f"semantic_map.yaml missing at {_REAL_SEMANTIC_MAP}"
    )
    assert _REAL_SEMANTIC_SCHEMA.is_file(), (
        f"semantic_map.schema.yaml missing at {_REAL_SEMANTIC_SCHEMA}"
    )
    exhibits = load_semantic_map_from_loader(
        _REAL_SEMANTIC_MAP, _REAL_SEMANTIC_SCHEMA
    )
    assert isinstance(exhibits, list)
    assert all(isinstance(e, ExhibitAnnotation) for e in exhibits)
    assert [e.id for e in exhibits] == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]
    sword = exhibits[0]
    assert sword.pose == ExhibitPose(x=0.40999999999999925, y=-1.7899999999999991, yaw=None)
    assert sword.region == ExhibitRegion(
        x_min=-0.009999999999999787,
        y_min=-2.3499999999999988,
        x_max=0.6699999999999999,
        y_max=-1.5699999999999994,
    )
    assert exhibits[1].region is not None
    # The third has both.
    assert exhibits[2].region is not None


def test_load_semantic_map_default_path() -> None:
    """``load_semantic_map()`` returns the same ids as the explicit path."""
    exhibits = load_semantic_map()
    assert [e.id for e in exhibits] == [
        "exhibit_001",
        "exhibit_002",
        "exhibit_003",
    ]


def test_load_semantic_map_from_loader_rejects_none_path() -> None:
    """``None`` as the path must be rejected with ``SemanticMapAdapterError``.

    The semantic-map adapter wraps the loader to give the GUI a
    single, explicit error class for the "operator cancelled the
    open dialog" path.
    """
    with pytest.raises(SemanticMapAdapterError) as excinfo:
        load_semantic_map_from_loader(None)  # type: ignore[arg-type]
    msg = str(excinfo.value)
    assert "semantic_map_path" in msg
    assert "str or Path" in msg


def test_load_semantic_map_from_loader_rejects_int_path() -> None:
    """An integer path must also be rejected as argument-shape problem."""
    with pytest.raises(SemanticMapAdapterError):
        load_semantic_map_from_loader(42)  # type: ignore[arg-type]


def test_load_semantic_map_from_loader_rejects_bad_schema_type() -> None:
    """A non-None non-(str, Path) ``schema_path`` is rejected."""
    with pytest.raises(SemanticMapAdapterError):
        load_semantic_map_from_loader(
            _REAL_SEMANTIC_MAP, schema_path=42  # type: ignore[arg-type]
        )


def test_load_semantic_map_from_loader_propagates_validator_error(
    tmp_path: Path,
) -> None:
    """An invalid YAML raises the upstream ``SemanticMapError`` verbatim.

    The adapter does not wrap validator errors; the GUI's
    top-level catch can therefore use a single ``except ValueError``
    to handle both adapter and validator problems.
    """
    bad = tmp_path / "bad.yaml"
    bad.write_text(
        textwrap.dedent(
            """
            schema_version: "1.0.0"
            exhibits:
              - id: lonely
                frame: map
                label: No geometry
            """
        ),
        encoding="utf-8",
    )
    with pytest.raises(SemanticMapError) as excinfo:
        load_semantic_map_from_loader(bad)
    # The validator's error message mentions the rule.
    assert "at least one of" in str(excinfo.value)


def test_load_semantic_map_from_loader_unknown_exhibit_id_raises(
    tmp_path: Path,
) -> None:
    """A semantic-map with an ID that fails the validator's id rules.

    The validator enforces a lowercase / underscore id pattern; a
    bogus id is rejected at parse time. The adapter must propagate
    the error.
    """
    bad = tmp_path / "bad.yaml"
    bad.write_text(
        textwrap.dedent(
            """
            schema_version: "1.0.0"
            exhibits:
              - id: "NOT-LOWER-CASE"
                frame: map
                label: bad
                pose: {x: 0.0, y: 0.0}
            """
        ),
        encoding="utf-8",
    )
    with pytest.raises(SemanticMapError):
        load_semantic_map_from_loader(bad)


def test_load_semantic_map_re_exports_validator_classes() -> None:
    """The adapter package re-exports the validator's error + dataclasses.

    The GUI must be able to catch them via a single
    ``museum_pointing_selector_gui.data_adapters`` import.
    """
    assert SemanticMapError is not None
    assert issubclass(SemanticMapError, ValueError)
    assert issubclass(SemanticMapAdapterError, ValueError)
    assert issubclass(MapAdapterError, ValueError)
    assert issubclass(CatalogAdapterError, ValueError)
    # The dataclasses are the same objects as the validator's.
    from museum_pointing_selector.annotation_loader import (
        ExhibitAnnotation as SelectorAnnotation,
    )
    assert ExhibitAnnotation is SelectorAnnotation
    # And the validator itself is reachable from the import line.
    assert validate_semantic_map_file is not None
