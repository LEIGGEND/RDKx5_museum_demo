"""Map loader and world/pixel coordinate transforms for the museum annotator GUI.

This module owns the **Task 5** deliverable: it reads
``museum_map.yaml`` (the ROS 2 nav-style map description shipped at
``src/originbot_navigation/maps/museum_map.yaml``) and gives the rest
of the GUI a small, well-typed surface for two related concerns.

* **Metadata loading.** :func:`load_map_metadata` parses the YAML and
  returns a :class:`MapMetadata` carrying the image path, the
  resolution in metres per pixel, the world-frame origin
  ``[x, y, theta]`` and the optional mode/negate/threshold fields
  defined by the ROS 2 ``map_server`` convention.
* **World <-> pixel transforms.** :func:`world_to_pixel` and
  :func:`pixel_to_world` are exact inverses. The round trip
  ``world -> pixel -> world`` reproduces the input within
  ``1e-6`` (in fact, it is exact for the values a human operator
  types into the GUI).
* **Image path resolution.** :func:`resolve_image_path` applies the
  ROS 2 rule that ``image`` in the YAML is a path **relative to the
  directory containing the YAML** and returns the absolute path on
  disk, raising :class:`MapLoaderError` if the file is missing.
* **PGM verification.** :func:`read_pgm_dimensions` parses the magic
  ``P5``/``P6`` header of the map image so the GUI can cross-check
  that the loaded metadata is consistent with the actual file
  (262x210 for the museum map). The function never touches the
  pixel data; it can be called on large maps without loading them
  into memory.

The module is pure Python - it uses only the standard library and
PyYAML, which is already a transitive dependency of
``museum_pointing_selector`` and ``museum_guide``.

Public surface
--------------

* :class:`MapLoaderError` - raised on any I/O or shape problem.
* :class:`MapMetadata` - typed return value of :func:`load_map_metadata`.
* :func:`load_map_metadata` - the metadata loader.
* :func:`world_to_pixel` - world-frame (x, y) -> pixel (px_x, px_y).
* :func:`pixel_to_world` - inverse of :func:`world_to_pixel`.
* :func:`resolve_image_path` - YAML path -> absolute image path.
* :func:`read_pgm_dimensions` - PGM file path -> (width, height, maxval).

Coordinate convention
---------------------

ROS 2 ``map_server`` stores ``origin`` as the world-frame position of
the **lower-left** corner of the map, with the y-axis pointing up.
The PGM/PNG image, however, stores pixels with row ``0`` at the
**top** of the image. The transforms in this module expose pixel
coordinates in the world-aligned sense:

.. code-block:: text

    px_x = (world_x - origin_x) / resolution
    px_y = (world_y - origin_y) / resolution

i.e. ``px_y`` measures the offset from the **bottom** of the map, in
pixel units, the same convention used by ``nav_msgs/OccupancyGrid``.
To obtain a PGM row index from a pixel y, use::

    row = (height - 1) - int(round(py))

The transforms are mathematical inverses. The PGM y-flip is a
rendering concern owned by ``canvas_view``; this module stays
coordinate-pure.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional, Tuple, Union

import yaml


# ---------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------


class MapLoaderError(ValueError):
    """Raised when a map YAML or PGM cannot be loaded or is malformed.

    The class is a ``ValueError`` subclass so callers that prefer a
    broad ``except ValueError`` keep working. The message always
    starts with the absolute path of the offending file so evidence
    scripts and GUI dialogs can surface it verbatim.
    """


# ---------------------------------------------------------------------------
# Typed result
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class MapMetadata:
    """Typed view of a ROS 2 ``map_server`` YAML document.

    Attributes
    ----------
    image:
        The raw relative image path string from the YAML (e.g.
        ``museum_map.pgm``). The path is **relative to the directory
        containing the YAML**, per the ROS 2 ``map_server`` rule.
        Use :func:`resolve_image_path` to obtain an absolute path.
    resolution:
        Metres per pixel. Guaranteed finite and strictly positive.
    origin:
        ``(x, y, theta)`` in the world frame. ``x`` and ``y`` are
        in metres, ``theta`` is the yaw in radians. All three are
        guaranteed finite. A 2-element YAML origin is promoted to
        ``(x, y, 0.0)``.
    mode:
        Optional ``mode`` field (``trinary`` / ``scale`` / ``raw``).
        ``None`` if the document omitted the field.
    negate:
        Optional ``negate`` flag (``0`` or ``1``). ``None`` if
        absent.
    occupied_thresh:
        Optional occupied threshold (0..1). ``None`` if absent.
    free_thresh:
        Optional free threshold (0..1). ``None`` if absent.
    raw:
        The full parsed YAML document, kept verbatim for debugging
        and for callers that need additional fields we did not
        project.
    """

    image: str
    resolution: float
    origin: Tuple[float, float, float]
    mode: Optional[str] = None
    negate: Optional[int] = None
    occupied_thresh: Optional[float] = None
    free_thresh: Optional[float] = None
    raw: Any = None


# ---------------------------------------------------------------------------
# Internal coercion helpers
# ---------------------------------------------------------------------------


def _coerce_finite_float(value: Any, field_name: str, path: Path) -> float:
    """Return ``float(value)`` iff the value is a finite real number.

    Booleans are rejected (a ``bool`` is an ``int`` subclass and
    would otherwise sneak through). ``None``, strings, and
    non-finite numbers raise :class:`MapLoaderError` with a
    context-rich message of the form ``<path>: <field>=<repr> ...``.
    """
    if isinstance(value, bool) or value is None or not isinstance(
        value, (int, float)
    ):
        raise MapLoaderError(
            f"{path}: {field_name}={value!r} is not a finite number"
        )
    f = float(value)
    if not math.isfinite(f):
        raise MapLoaderError(
            f"{path}: {field_name}={f!r} is not a finite number"
        )
    return f


def _coerce_optional_float(
    value: Any, field_name: str, path: Path
) -> Optional[float]:
    """Like :func:`_coerce_finite_float` but returns ``None`` for
    absent values instead of raising."""
    if value is None:
        return None
    return _coerce_finite_float(value, field_name, path)


# ---------------------------------------------------------------------------
# Public loader
# ---------------------------------------------------------------------------


def load_map_metadata(yaml_path: Union[str, Path]) -> MapMetadata:
    """Load a ROS 2 ``map_server`` YAML and return a :class:`MapMetadata`.

    Parameters
    ----------
    yaml_path:
        Path to the map metadata YAML. Typically
        ``/root/robot_ws/src/originbot_navigation/maps/museum_map.yaml``.

    Returns
    -------
    MapMetadata

    Raises
    ------
    MapLoaderError
        Raised (never silently swallowed) for:

        * missing file,
        * unparseable YAML,
        * a non-dict top-level document,
        * missing ``image`` / ``resolution`` / ``origin``,
        * non-string ``image``,
        * non-finite or out-of-range ``resolution`` / ``origin``
          components.
    """
    path = Path(yaml_path).expanduser().resolve()

    if not path.is_file():
        raise MapLoaderError(f"{path}: map metadata file not found")

    try:
        with path.open("r", encoding="utf-8") as fh:
            document = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise MapLoaderError(f"{path}: YAML parse error: {exc}") from exc

    if not isinstance(document, dict):
        raise MapLoaderError(
            f"{path}: top-level YAML must be a mapping, got "
            f"{type(document).__name__}"
        )

    # ``image`` is the only mandatory string field. The ROS 2 nav
    # convention is to write it as a path **relative to the directory
    # containing the YAML**. We preserve the raw string verbatim and
    # let :func:`resolve_image_path` apply the resolution rule.
    raw_image = document.get("image")
    if raw_image is None:
        raise MapLoaderError(f"{path}: missing required field 'image'")
    if not isinstance(raw_image, str) or not raw_image.strip():
        raise MapLoaderError(
            f"{path}: 'image' must be a non-empty string, got "
            f"{raw_image!r}"
        )

    if "resolution" not in document:
        raise MapLoaderError(
            f"{path}: missing required field 'resolution'"
        )
    resolution = _coerce_finite_float(
        document["resolution"], "resolution", path
    )
    if resolution <= 0.0:
        raise MapLoaderError(
            f"{path}: resolution must be > 0, got {resolution!r}"
        )

    if "origin" not in document:
        raise MapLoaderError(f"{path}: missing required field 'origin'")
    raw_origin = document["origin"]
    if not isinstance(raw_origin, (list, tuple)) or len(raw_origin) not in (
        2,
        3,
    ):
        raise MapLoaderError(
            f"{path}: 'origin' must be a 2- or 3-element list, got "
            f"{raw_origin!r}"
        )
    origin_floats: List[float] = [
        _coerce_finite_float(v, f"origin[{i}]", path)
        for i, v in enumerate(raw_origin)
    ]
    while len(origin_floats) < 3:
        origin_floats.append(0.0)

    mode = document.get("mode")
    if mode is not None and not isinstance(mode, str):
        raise MapLoaderError(
            f"{path}: 'mode' must be a string when present, got "
            f"{mode!r}"
        )

    negate = document.get("negate")
    if negate is not None and (
        isinstance(negate, bool)
        or not isinstance(negate, int)
        or negate not in (0, 1)
    ):
        raise MapLoaderError(
            f"{path}: 'negate' must be 0 or 1, got {negate!r}"
        )

    occupied = _coerce_optional_float(
        document.get("occupied_thresh"), "occupied_thresh", path
    )
    free = _coerce_optional_float(
        document.get("free_thresh"), "free_thresh", path
    )

    return MapMetadata(
        image=raw_image,
        resolution=resolution,
        origin=(
            origin_floats[0],
            origin_floats[1],
            origin_floats[2],
        ),
        mode=mode,
        negate=negate,
        occupied_thresh=occupied,
        free_thresh=free,
        raw=document,
    )


# ---------------------------------------------------------------------------
# Coordinate transforms
# ---------------------------------------------------------------------------


def world_to_pixel(
    world_x: float,
    world_y: float,
    metadata: MapMetadata,
) -> Tuple[float, float]:
    """Convert world-frame ``(x, y)`` to mathematical pixel coordinates.

    The returned pixel coordinates are aligned with the world frame:
    ``px_x`` grows to the right and ``px_y`` grows **upward**, the
    same convention used by ``nav_msgs/OccupancyGrid``. To convert
    ``px_y`` to a PGM row index (which counts downward from the top
    of the image) the caller applies::

        row = (height - 1) - px_y

    The transform is the literal ROS 2 nav rule:

    .. code-block:: text

        px_x = (world_x - origin_x) / resolution
        px_y = (world_y - origin_y) / resolution

    Parameters
    ----------
    world_x, world_y:
        World-frame coordinates in metres. Accepted as ``int`` or
        ``float``; the return is always ``float``.
    metadata:
        A :class:`MapMetadata` returned by :func:`load_map_metadata`.

    Returns
    -------
    (px_x, px_y) as a 2-tuple of ``float``, in pixel units. The
    values are not necessarily integer; callers that need pixel
    indices should round / cast explicitly.
    """
    if not isinstance(metadata, MapMetadata):
        raise TypeError(
            "world_to_pixel: metadata must be a MapMetadata, got "
            f"{type(metadata).__name__}"
        )
    origin_x, origin_y, _ = metadata.origin
    res = float(metadata.resolution)
    px_x = (float(world_x) - origin_x) / res
    px_y = (float(world_y) - origin_y) / res
    return (px_x, px_y)


def pixel_to_world(
    px_x: float,
    px_y: float,
    metadata: MapMetadata,
) -> Tuple[float, float]:
    """Inverse of :func:`world_to_pixel`.

    .. code-block:: text

        world_x = px_x * resolution + origin_x
        world_y = px_y * resolution + origin_y

    Parameters
    ----------
    px_x, px_y:
        Pixel coordinates (world-aligned, in pixel units). Accepted
        as ``int`` or ``float``; the return is always ``float``.
    metadata:
        A :class:`MapMetadata` returned by :func:`load_map_metadata`.

    Returns
    -------
    (world_x, world_y) as a 2-tuple of ``float``, in metres.
    """
    if not isinstance(metadata, MapMetadata):
        raise TypeError(
            "pixel_to_world: metadata must be a MapMetadata, got "
            f"{type(metadata).__name__}"
        )
    origin_x, origin_y, _ = metadata.origin
    res = float(metadata.resolution)
    world_x = float(px_x) * res + origin_x
    world_y = float(px_y) * res + origin_y
    return (world_x, world_y)


# ---------------------------------------------------------------------------
# Image path resolution
# ---------------------------------------------------------------------------


def resolve_image_path(yaml_path: Union[str, Path]) -> Path:
    """Return the absolute path of the image referenced by ``yaml_path``.

    The ROS 2 ``map_server`` convention stores the ``image`` field as
    a path **relative to the directory containing the YAML** (e.g.
    ``museum_map.pgm`` next to ``museum_map.yaml``). This function
    reads the YAML, applies that resolution rule, and returns the
    absolute path on disk.

    The image file must exist on disk; otherwise
    :class:`MapLoaderError` is raised with a single-line message
    suitable for GUI dialogs and evidence logs.

    Parameters
    ----------
    yaml_path:
        Path to the map metadata YAML.

    Returns
    -------
    pathlib.Path
        Absolute path of the image. ``resolve()``-d so any
        ``..``/``~``/symlink segments are normalised.

    Raises
    ------
    MapLoaderError
        Raised (never silently swallowed) for:

        * missing YAML file,
        * unparseable YAML,
        * a non-dict top-level document,
        * missing or non-string ``image`` field,
        * the resolved image path not pointing at a regular file.
    """
    yaml_file = Path(yaml_path).expanduser().resolve()

    if not yaml_file.is_file():
        raise MapLoaderError(
            f"{yaml_file}: map metadata file not found"
        )

    try:
        with yaml_file.open("r", encoding="utf-8") as fh:
            document = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise MapLoaderError(
            f"{yaml_file}: YAML parse error: {exc}"
        ) from exc

    if not isinstance(document, dict):
        raise MapLoaderError(
            f"{yaml_file}: top-level YAML must be a mapping, got "
            f"{type(document).__name__}"
        )

    raw_image = document.get("image")
    if raw_image is None:
        raise MapLoaderError(
            f"{yaml_file}: missing required field 'image' - cannot "
            f"resolve image path"
        )
    if not isinstance(raw_image, str) or not raw_image.strip():
        raise MapLoaderError(
            f"{yaml_file}: 'image' must be a non-empty string, got "
            f"{raw_image!r}"
        )

    candidate = (yaml_file.parent / raw_image).resolve()
    if not candidate.is_file():
        raise MapLoaderError(
            f"{yaml_file}: image file not found at {candidate} "
            f"(relative 'image' field was {raw_image!r})"
        )
    return candidate


# ---------------------------------------------------------------------------
# PGM header reader
# ---------------------------------------------------------------------------


def read_pgm_dimensions(
    pgm_path: Union[str, Path],
) -> Tuple[int, int, int]:
    """Read a PGM (P5) or PPM (P6) header and return ``(w, h, maxval)``.

    The function parses only the header - it never touches the
    pixel data, so it is safe to call on large maps. The PGM/PPM
    grammar we accept is the standard one:

    .. code-block:: text

        P5
        # any number of comment lines
        <width> <height>
        <maxval>
        <one whitespace byte>
        <binary pixel data>

    Whitespace is ``[ \\t\\n\\r\\f\\v]+`` and any line whose first
    non-whitespace byte is ``#`` is treated as a comment. The
    function reads at most 4096 bytes from the head of the file;
    the museum map's full header is well under 64 bytes.

    Parameters
    ----------
    pgm_path:
        Path to the PGM/PPM file.

    Returns
    -------
    (width, height, maxval) as a 3-tuple of ``int``.

    Raises
    ------
    MapLoaderError
        Raised for missing file, non-P5/P6 magic, truncated header,
        non-integer width/height/maxval, or out-of-range values.
    """
    path = Path(pgm_path).expanduser().resolve()
    if not path.is_file():
        raise MapLoaderError(f"{path}: PGM file not found")

    try:
        with path.open("rb") as fh:
            head = fh.read(4096)
    except OSError as exc:
        raise MapLoaderError(f"{path}: cannot read PGM: {exc}") from exc

    if not head:
        raise MapLoaderError(f"{path}: PGM file is empty")

    # Tokenise the header, skipping # comments and any whitespace.
    tokens: List[bytes] = []
    i = 0
    n = len(head)
    while i < n and len(tokens) < 4:
        b = head[i]
        if b in (0x20, 0x09, 0x0A, 0x0B, 0x0C, 0x0D):
            i += 1
            continue
        if b == 0x23:  # '#'
            i += 1
            while i < n and head[i] != 0x0A:
                i += 1
            continue
        # Start of a token.
        start = i
        i += 1
        while i < n and head[i] not in (
            0x20,
            0x09,
            0x0A,
            0x0B,
            0x0C,
            0x0D,
            0x23,
        ):
            i += 1
        tokens.append(head[start:i])

    if len(tokens) < 4:
        raise MapLoaderError(
            f"{path}: PGM header truncated, got tokens {tokens!r}"
        )

    magic = tokens[0]
    if magic not in (b"P5", b"P6"):
        raise MapLoaderError(
            f"{path}: only P5 (PGM) / P6 (PPM) is supported, got "
            f"magic {magic!r}"
        )

    try:
        width = int(tokens[1])
        height = int(tokens[2])
        maxval = int(tokens[3])
    except ValueError as exc:
        raise MapLoaderError(
            f"{path}: PGM width/height/maxval are not integers: {exc}"
        ) from exc

    if width <= 0 or height <= 0:
        raise MapLoaderError(
            f"{path}: PGM dimensions must be positive, got "
            f"{width}x{height}"
        )
    if not 0 < maxval < 65536:
        raise MapLoaderError(
            f"{path}: PGM maxval out of range (1..65535), got {maxval}"
        )
    return (width, height, maxval)


__all__ = [
    "MapLoaderError",
    "MapMetadata",
    "load_map_metadata",
    "world_to_pixel",
    "pixel_to_world",
    "resolve_image_path",
    "read_pgm_dimensions",
]
