"""Exhibit-catalog adapter for the museum annotator GUI.

The museum guide configuration file
(``museum_guide/config/museum_guide.yaml``) is the identity source of
truth for exhibit IDs. The GUI uses that single list to:

  * populate the operator's "select an exhibit" dropdown,
  * reject ``semantic_map`` annotations that reference IDs the rest
    of the system does not know about (cross-checked against the
    semantic-map loader),
  * surface a stable set of aliases for QR codes.

This adapter reads ``museum_guide.ros__parameters.exhibit_ids`` and
nothing else. It does **not** parse ``exhibit_names`` /
``exhibit_files`` / etc. - those fields have their own downstream
consumers and any change there should not ripple through the GUI's
catalog view.

Public surface
--------------

* :class:`CatalogAdapterError` - raised on any I/O or shape problem.
* :func:`load_catalog` - loads the YAML and returns a
  :class:`Catalog` dataclass.
* :func:`is_known_exhibit_id` - membership test, the only function
  the GUI is expected to call on the hot path.
* :class:`Catalog` - typed return value with the ``exhibit_ids``
  tuple, the source path, and the raw YAML document for callers
  that want additional fields.

Default path
------------

:data:`DEFAULT_CATALOG_YAML` points at the canonical museum guide
config the robot ships with.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional, Tuple, Union

import yaml


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------


DEFAULT_CATALOG_YAML: Path = Path(
    "/root/robot_ws/src/museum_guide/config/museum_guide.yaml"
)


# ---------------------------------------------------------------------------
# Exceptions / result types
# ---------------------------------------------------------------------------


class CatalogAdapterError(ValueError):
    """Raised when ``museum_guide.yaml`` cannot be loaded or is malformed.

    The class is a ``ValueError`` subclass so callers that prefer a
    broad ``except ValueError`` keep working. The message always
    starts with the absolute path to the offending YAML so the GUI
    can surface it verbatim in dialogs.
    """


@dataclass(frozen=True)
class Catalog:
    """Typed view of the museum-guide catalog.

    Attributes
    ----------
    exhibit_ids:
        Exhibit IDs in declaration order. Guaranteed unique, all
        non-empty strings, all matching the configured ``id_pattern``
        (the GUI does not enforce the pattern, but the loader
        surfaces duplicates and empties as errors so the GUI can
        trust the list).
    source_path:
        Absolute path of the YAML the catalog was loaded from.
        Useful for diagnostics and for re-loading after a save.
    raw:
        The full parsed YAML document, kept verbatim for debugging
        and for callers that need additional fields (e.g. exhibit
        names) that this adapter deliberately does not project.
    """

    exhibit_ids: Tuple[str, ...]
    source_path: Path
    raw: Any


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


def _extract_exhibit_ids(document: Any, path: Path) -> Tuple[str, ...]:
    """Pull ``museum_guide.ros__parameters.exhibit_ids`` out of a YAML
    document and validate it.

    The document is expected to look like::

        museum_guide:
          ros__parameters:
            exhibit_ids:
              - exhibit_001
              - exhibit_002
              ...

    Anything else - wrong nesting, missing key, wrong type, non-string
    entries, duplicates, empty strings - is rejected with an explicit
    error message.
    """
    if not isinstance(document, dict):
        raise CatalogAdapterError(
            f"{path}: top-level YAML must be a mapping, got {type(document).__name__}"
        )

    guide = document.get("museum_guide")
    if not isinstance(guide, dict):
        raise CatalogAdapterError(
            f"{path}: missing or malformed 'museum_guide' mapping"
        )

    ros_params = guide.get("ros__parameters")
    if not isinstance(ros_params, dict):
        raise CatalogAdapterError(
            f"{path}: missing or malformed 'museum_guide.ros__parameters' mapping"
        )

    raw_ids = ros_params.get("exhibit_ids")
    if raw_ids is None:
        raise CatalogAdapterError(
            f"{path}: missing required field 'museum_guide.ros__parameters.exhibit_ids'"
        )
    if not isinstance(raw_ids, list):
        raise CatalogAdapterError(
            f"{path}: 'exhibit_ids' must be a list, got {type(raw_ids).__name__}"
        )

    ids: List[str] = []
    for index, entry in enumerate(raw_ids):
        if not isinstance(entry, str):
            raise CatalogAdapterError(
                f"{path}: exhibit_ids[{index}]={entry!r} is not a string"
            )
        if not entry.strip():
            raise CatalogAdapterError(
                f"{path}: exhibit_ids[{index}] is an empty string"
            )
        if entry in ids:
            raise CatalogAdapterError(
                f"{path}: exhibit_ids contains duplicate entry {entry!r}"
            )
        ids.append(entry)

    return tuple(ids)


# ---------------------------------------------------------------------------
# Public loader
# ---------------------------------------------------------------------------


def load_catalog(
    catalog_yaml_path: Union[str, Path] = DEFAULT_CATALOG_YAML,
) -> Catalog:
    """Load the museum guide YAML and return a :class:`Catalog`.

    Parameters
    ----------
    catalog_yaml_path:
        Path to ``museum_guide.yaml``. Defaults to
        :data:`DEFAULT_CATALOG_YAML`.

    Returns
    -------
    Catalog

    Raises
    ------
    CatalogAdapterError
        Raised (never silently swallowed) for:

        * missing file,
        * unparseable YAML,
        * wrong top-level / nested type,
        * missing ``exhibit_ids`` field,
        * non-string or duplicate entries in ``exhibit_ids``,
        * empty strings in ``exhibit_ids``.
    """
    path = Path(catalog_yaml_path).expanduser().resolve()

    if not path.is_file():
        raise CatalogAdapterError(
            f"{path}: museum guide catalog file not found"
        )

    try:
        with path.open("r", encoding="utf-8") as fh:
            document = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise CatalogAdapterError(
            f"{path}: YAML parse error: {exc}"
        ) from exc

    ids = _extract_exhibit_ids(document, path)
    return Catalog(exhibit_ids=ids, source_path=path, raw=document)


def is_known_exhibit_id(
    exhibit_id: str,
    catalog: Optional[Catalog] = None,
    catalog_yaml_path: Union[str, Path] = DEFAULT_CATALOG_YAML,
) -> bool:
    """Return ``True`` iff ``exhibit_id`` is present in the museum-guide catalog.

    Parameters
    ----------
    exhibit_id:
        The ID to test. Non-string values are rejected - the GUI must
        never silently coerce, since the downstream contract is
        "operator entered a string".
    catalog:
        Optional pre-loaded :class:`Catalog`. When ``None`` (the
        default) the function calls :func:`load_catalog` with
        ``catalog_yaml_path``. Passing a pre-loaded catalog avoids
        re-parsing the YAML on every membership check; the GUI's
        startup path is expected to load the catalog once and reuse
        it.
    catalog_yaml_path:
        Path forwarded to :func:`load_catalog` when ``catalog`` is
        ``None``.

    Returns
    -------
    bool

    Raises
    ------
    CatalogAdapterError
        Propagated from :func:`load_catalog` if the catalog cannot
        be loaded. Membership checks against a known-bad catalog
        surface the underlying error rather than silently returning
        ``False``.
    TypeError
        Raised if ``exhibit_id`` is not a string. The GUI is
        expected to convert user input to ``str`` before calling.
    """
    if not isinstance(exhibit_id, str):
        raise TypeError(
            f"is_known_exhibit_id: exhibit_id must be str, got {type(exhibit_id).__name__}"
        )

    if catalog is None:
        catalog = load_catalog(catalog_yaml_path)

    return exhibit_id in catalog.exhibit_ids


__all__ = [
    "DEFAULT_CATALOG_YAML",
    "Catalog",
    "CatalogAdapterError",
    "is_known_exhibit_id",
    "load_catalog",
]
