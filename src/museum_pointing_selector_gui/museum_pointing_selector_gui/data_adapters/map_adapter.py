"""Map-metadata adapter for the museum annotator GUI.

Loads the museum nav-style map description YAML and
returns just the bits the GUI cares about:

  * the PGM/PNG image path, resolved **relative to the map directory**
    (the ROS 2 convention: ``image`` is a relative path),
  * the resolution in metres per pixel,
  * the world-frame origin ``[x, y, theta]``.

The module is intentionally pure-Python: it uses :mod:`yaml.safe_load`
from PyYAML, which is already a transitive dependency of the
``museum_pointing_selector`` and ``museum_guide`` packages.

Public surface
--------------

* :class:`MapAdapterError` - raised on any I/O or shape problem so
  callers (the GUI, tests, evidence scripts) can surface a single
  explicit message.
* :func:`load_map_metadata` - the only loader; takes a path and
  returns a :class:`MapMetadata` dataclass.
* :class:`MapMetadata` - typed return value.

Default path
------------

:data:`DEFAULT_MAP_YAML` points at the canonical map description the
robot ships with. Tests and the GUI can either import that constant
or pass an explicit ``map_yaml_path`` argument.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional, Union

import yaml


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------


DEFAULT_MAP_YAML: Path = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map_v5.yaml"
)


# ---------------------------------------------------------------------------
# Exceptions / result types
# ---------------------------------------------------------------------------


class MapAdapterError(ValueError):
    """Raised when ``museum_map.yaml`` cannot be loaded or is malformed.

    The message is a single line of the form ``<path>: <reason>`` so
    evidence scripts can grep against it. The class is a ``ValueError``
    subclass so callers that prefer a broad ``except ValueError`` keep
    working.
    """


@dataclass(frozen=True)
class MapMetadata:
    """Typed view of a museum_map.yaml document.

    Attributes
    ----------
    image_path:
        Path to the map image (``museum_map.pgm`` by default). Stored
        **relative to the directory containing the YAML file** so the
        caller can choose how to resolve it (filesystem path, ROS
        package URL, embedded resource, ...). The raw value as written
        in YAML is preserved.
    resolution:
        Metres per pixel. Guaranteed finite and strictly positive.
    origin:
        ``[x, y, theta]`` in the world frame. ``x``/``y`` are in
        metres, ``theta`` is the yaw in radians. All three are
        guaranteed finite.
    mode:
        Optional ``mode`` field (``trinary`` / ``scale`` / ``raw``).
        ``None`` if the document omitted the field.
    negate:
        Optional ``negate`` flag (``0`` or ``1``). ``None`` if the
        document omitted the field.
    occupied_thresh:
        Optional occupied-threshold. ``None`` if absent.
    free_thresh:
        Optional free-threshold. ``None`` if absent.
    raw:
        The full parsed YAML document, kept verbatim for debugging and
        for callers that need additional fields we did not project.
    """

    image_path: str
    resolution: float
    origin: List[float]
    mode: Optional[str] = None
    negate: Optional[int] = None
    occupied_thresh: Optional[float] = None
    free_thresh: Optional[float] = None
    raw: Any = None


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


def _coerce_finite_float(value: Any, field_name: str, path: Path) -> float:
    """Return ``float(value)`` if the value is a finite real number.

    Booleans are rejected (a ``bool`` is an ``int`` subclass and would
    otherwise sneak through). ``None``, strings, and non-finite
    numbers raise :class:`MapAdapterError` with a context-rich message.
    """
    if isinstance(value, bool) or value is None or not isinstance(
        value, (int, float)
    ):
        raise MapAdapterError(
            f"{path}: {field_name}={value!r} is not a finite number"
        )
    f = float(value)
    if not math.isfinite(f):
        raise MapAdapterError(
            f"{path}: {field_name}={f!r} is not a finite number"
        )
    return f


def _coerce_optional_float(value: Any, field_name: str, path: Path) -> Optional[float]:
    """Same as :func:`_coerce_finite_float` but returns ``None`` for
    absent / unset values instead of raising."""
    if value is None:
        return None
    return _coerce_finite_float(value, field_name, path)


# ---------------------------------------------------------------------------
# Public loader
# ---------------------------------------------------------------------------


def load_map_metadata(
    map_yaml_path: Union[str, Path] = DEFAULT_MAP_YAML,
) -> MapMetadata:
    """Load ``museum_map.yaml`` and return a :class:`MapMetadata`.

    Parameters
    ----------
    map_yaml_path:
        Path to the map metadata YAML. Defaults to
        :data:`DEFAULT_MAP_YAML` - the path shipped with
        ``originbot_navigation``.

    Returns
    -------
    MapMetadata

    Raises
    ------
    MapAdapterError
        Raised (never silently swallowed) for:

        * missing file,
        * unparseable YAML,
        * a non-dict top-level document,
        * missing ``image`` / ``resolution`` / ``origin``,
        * non-string ``image``,
        * non-finite or out-of-range ``resolution`` / ``origin``
          components.

    The error message always starts with the absolute path to the
    offending YAML so the GUI can surface it verbatim in dialogs.
    """
    path = Path(map_yaml_path).expanduser().resolve()

    if not path.is_file():
        raise MapAdapterError(f"{path}: map metadata file not found")

    try:
        with path.open("r", encoding="utf-8") as fh:
            document = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise MapAdapterError(f"{path}: YAML parse error: {exc}") from exc

    if not isinstance(document, dict):
        raise MapAdapterError(
            f"{path}: top-level YAML must be a mapping, got {type(document).__name__}"
        )

    # ``image`` is the only mandatory string field. The ROS 2 nav
    # convention is to write it as a path **relative to the directory
    # containing the YAML** (e.g. ``museum_map.pgm`` next to
    # ``museum_map.yaml``). We preserve that exact string.
    raw_image = document.get("image")
    if raw_image is None:
        raise MapAdapterError(f"{path}: missing required field 'image'")
    if not isinstance(raw_image, str) or not raw_image.strip():
        raise MapAdapterError(
            f"{path}: 'image' must be a non-empty string, got {raw_image!r}"
        )

    # ``resolution`` must be a strictly positive finite number.
    if "resolution" not in document:
        raise MapAdapterError(f"{path}: missing required field 'resolution'")
    resolution = _coerce_finite_float(
        document["resolution"], "resolution", path
    )
    if resolution <= 0.0:
        raise MapAdapterError(
            f"{path}: resolution must be > 0, got {resolution!r}"
        )

    # ``origin`` is the 3-element ``[x, y, theta]`` list. ROS 2 nav
    # also accepts a 2-element ``[x, y]`` in which case ``theta`` is
    # 0; we surface the 2-element case as 0 to keep the return type
    # stable, but explicitly reject anything else.
    if "origin" not in document:
        raise MapAdapterError(f"{path}: missing required field 'origin'")
    raw_origin = document["origin"]
    if not isinstance(raw_origin, (list, tuple)) or len(raw_origin) not in (2, 3):
        raise MapAdapterError(
            f"{path}: 'origin' must be a 2- or 3-element list, got {raw_origin!r}"
        )
    origin_floats: List[float] = [
        _coerce_finite_float(v, f"origin[{i}]", path)
        for i, v in enumerate(raw_origin)
    ]
    if len(origin_floats) == 2:
        origin_floats.append(0.0)

    # Optional fields: best-effort coercion, ``None`` when absent.
    mode = document.get("mode")
    if mode is not None and not isinstance(mode, str):
        raise MapAdapterError(
            f"{path}: 'mode' must be a string when present, got {mode!r}"
        )

    negate = document.get("negate")
    if negate is not None and (
        isinstance(negate, bool) or not isinstance(negate, int) or negate not in (0, 1)
    ):
        raise MapAdapterError(
            f"{path}: 'negate' must be 0 or 1, got {negate!r}"
        )

    occupied = _coerce_optional_float(
        document.get("occupied_thresh"), "occupied_thresh", path
    )
    free = _coerce_optional_float(
        document.get("free_thresh"), "free_thresh", path
    )

    return MapMetadata(
        image_path=raw_image,
        resolution=resolution,
        origin=origin_floats,
        mode=mode,
        negate=negate,
        occupied_thresh=occupied,
        free_thresh=free,
        raw=document,
    )


__all__ = [
    "DEFAULT_MAP_YAML",
    "MapAdapterError",
    "MapMetadata",
    "load_map_metadata",
]
