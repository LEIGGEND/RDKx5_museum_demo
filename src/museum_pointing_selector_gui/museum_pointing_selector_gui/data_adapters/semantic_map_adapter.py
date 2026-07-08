"""Semantic-map adapter for the museum annotator GUI.

Thin re-export of :mod:`museum_pointing_selector.annotation_loader`.
The GUI must never reach into the underlying validator or
re-implement its schema - the loader is the single source of truth
for what constitutes a valid ``semantic_map.yaml``.

This module exists so the GUI's import line looks like::

    from museum_pointing_selector_gui.data_adapters import load_semantic_map

instead of::

    from museum_pointing_selector.annotation_loader import load_annotations

That gives us a single seam in the codebase: if the loader is ever
moved (e.g. into a shared ``museum_data`` package), the GUI is
updated in one place, not in every widget.

Public surface
--------------

* :class:`SemanticMapAdapterError` - raised for problems the loader
  does not handle (e.g. caller passed a non-Path-like argument, or
  the GUI received a ``None`` path because the user cancelled an
  open dialog). Pure re-wrapping errors surface as
  ``SemanticMapError`` from the loader verbatim.
* :func:`load_semantic_map` - default-path convenience wrapper around
  the loader.
* :func:`load_semantic_map_from_loader` - same function but with an
  explicit path, exposed for tests and for the GUI's "load
  alternative semantic map" flow.

Default path
------------

:data:`DEFAULT_SEMANTIC_MAP_YAML` points at the canonical semantic
map the operator author ships with. :data:`DEFAULT_SEMANTIC_MAP_SCHEMA`
points at the matching schema; the loader accepts ``schema_path=None``
and falls back to its built-in defaults, so the GUI does not have to
pass the schema explicitly.
"""

from __future__ import annotations

from pathlib import Path
from typing import List, Optional, Union

from museum_pointing_selector.annotation_loader import (
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
    SemanticMapError,
    load_annotations,
)


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------


DEFAULT_SEMANTIC_MAP_YAML: Path = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/semantic_map_museum_map_v5.yaml"
)
DEFAULT_SEMANTIC_MAP_SCHEMA: Path = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.schema.yaml"
)


# ---------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------


class SemanticMapAdapterError(ValueError):
    """Raised for adapter-level problems (e.g. invalid path type).

    Validation problems raised by the underlying loader surface as
    :class:`SemanticMapError` (a :class:`ValueError` subclass) and
    are propagated verbatim. The GUI's top-level catch can therefore
    use a single ``except ValueError`` to handle both.
    """


# ---------------------------------------------------------------------------
# Public loaders
# ---------------------------------------------------------------------------


def load_semantic_map_from_loader(
    semantic_map_path: Union[str, Path],
    schema_path: Optional[Union[str, Path]] = None,
) -> List[ExhibitAnnotation]:
    """Wrap :func:`museum_pointing_selector.annotation_loader.load_annotations`.

    The wrapper exists to:

      * validate the path argument shape before forwarding to the
        loader (the loader is happy to accept any string, but the
        GUI wants a single explicit error class for the "operator
        cancelled the open dialog and we passed ``None``" path),
      * document the GUI-facing contract: returns
        :class:`List[ExhibitAnnotation]`, raises
        :class:`SemanticMapError` (or :class:`SemanticMapAdapterError`
        for argument-shape problems).

    Parameters
    ----------
    semantic_map_path:
        Path to the operator-authored ``semantic_map.yaml`` file.
        Must be ``str``/``os.PathLike``/``Path``; ``None`` and other
        types raise :class:`SemanticMapAdapterError` instead of
        surfacing as a downstream ``TypeError``.
    schema_path:
        Optional path to ``semantic_map.schema.yaml``. If omitted,
        the loader falls back to its built-in defaults.

    Returns
    -------
    list[ExhibitAnnotation]

    Raises
    ------
    SemanticMapAdapterError
        Argument-shape problem (e.g. ``None`` or non-string path).
    SemanticMapError
        Propagated verbatim from the loader / validator.
    """
    if semantic_map_path is None or not isinstance(
        semantic_map_path, (str, Path)
    ):
        raise SemanticMapAdapterError(
            "load_semantic_map_from_loader: "
            f"semantic_map_path must be str or Path, got {type(semantic_map_path).__name__}"
        )
    if schema_path is not None and not isinstance(schema_path, (str, Path)):
        raise SemanticMapAdapterError(
            "load_semantic_map_from_loader: "
            f"schema_path must be str, Path, or None, got {type(schema_path).__name__}"
        )

    return load_annotations(semantic_map_path, schema_path)


def load_semantic_map() -> List[ExhibitAnnotation]:
    """Load the default ``semantic_map.yaml`` shipped with the project.

    Returns
    -------
    list[ExhibitAnnotation]

    Raises
    ------
    SemanticMapError
        Propagated verbatim from the loader / validator.
    """
    return load_semantic_map_from_loader(
        DEFAULT_SEMANTIC_MAP_YAML,
        DEFAULT_SEMANTIC_MAP_SCHEMA,
    )


__all__ = [
    "DEFAULT_SEMANTIC_MAP_SCHEMA",
    "DEFAULT_SEMANTIC_MAP_YAML",
    "ExhibitAnnotation",
    "ExhibitPose",
    "ExhibitRegion",
    "SemanticMapAdapterError",
    "SemanticMapError",
    "load_semantic_map",
    "load_semantic_map_from_loader",
]
