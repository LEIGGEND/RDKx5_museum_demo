"""Annotation loader for the museum pointing selector.

Thin wrapper around :mod:`museum_pointing_selector.semantic_map_validator`
that:

  1. Calls :func:`validate_semantic_map_file` to obtain a
     :class:`SemanticMap` result (handles YAML parsing, schema-driven
     bounds resolution, duplicate IDs, bad frames, malformed pose /
     region, non-finite numbers, and out-of-bounds coordinates).
  2. Projects each validated exhibit into an :class:`ExhibitAnnotation`
     dataclass with explicit fields the rest of the system can depend
     on (``id``, ``frame``, ``label``, ``pose`` (x, y, yaw?),
     ``region`` (x_min, y_min, x_max, y_max)?, ``aliases``).
  3. Re-raises :class:`SemanticMapError` verbatim so callers (the ROS
     node, the operator script, tests) can decide how to surface
     validation failures. This module never swallows validator errors
     and never invents its own rules - the validator is the single
     source of truth for what constitutes a valid semantic map.

The module is intentionally pure-Python: no ``rclpy`` import, no ROS
runtime dependency. That keeps the loader usable from:

  * the museum-pointing-selector ROS node (Task 9+),
  * the operator annotation script (Task 12),
  * offline tests (Task 14, and the present Task 5 tests),
  * colcon / CI prerequisite checks.

Usage
-----

Programmatic:

    >>> from museum_pointing_selector.annotation_loader import load_annotations
    >>> exhibits = load_annotations(
    ...     "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml"
    ... )
    >>> [e.id for e in exhibits]
    ['exhibit_001', 'exhibit_002', 'exhibit_003']

CLI-equivalent (raises ``SemanticMapError`` on bad input):

    >>> from museum_pointing_selector.annotation_loader import load_annotations
    >>> from museum_pointing_selector.semantic_map_validator import SemanticMapError
    >>> try:
    ...     load_annotations("/path/to/duplicate_id.yaml")
    ... except SemanticMapError as exc:
    ...     print(str(exc))   # newline-joined list of [error] lines
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

from .semantic_map_validator import (
    SemanticMap,
    SemanticMapError,
    validate_semantic_map_file,
)


# ---------------------------------------------------------------------------
# Public dataclasses
# ---------------------------------------------------------------------------


@dataclass
class ExhibitPose:
    """2D pose in the exhibit's frame.

    ``yaw`` is optional because the semantic-map schema marks it as
    optional. The validator already enforced finiteness for both ``x``/
    ``y`` and (when present) ``yaw``.
    """

    x: float
    y: float
    yaw: Optional[float] = None


@dataclass
class ExhibitRegion:
    """Axis-aligned rectangle in the exhibit's frame.

    All four edges are guaranteed finite and ``x_min <= x_max`` /
    ``y_min <= y_max`` by the validator.
    """

    x_min: float
    y_min: float
    x_max: float
    y_max: float


@dataclass
class ExhibitAnnotation:
    """A single exhibit annotation ready for downstream consumers.

    The pose / region fields are optional because the schema only
    requires *one* of them per entry. At least one of them will be set
    on every annotation returned by :func:`load_annotations` (the
    validator enforces R7).
    """

    id: str
    frame: str
    label: str
    pose: Optional[ExhibitPose] = None
    region: Optional[ExhibitRegion] = None
    aliases: List[str] = field(default_factory=list)
    description: Optional[str] = None
    metadata: Dict[str, Any] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# Loader
# ---------------------------------------------------------------------------


def _coerce_optional_float(value: Any) -> Optional[float]:
    """Return ``float(value)`` if the value is a finite number, else None.

    Defensive coercion so a stray string or ``None`` slipped past a
    future validator change does not crash the loader. The validator
    is the source of truth; this is a belt-and-braces guard.
    """
    if value is None:
        return None
    if isinstance(value, bool):  # bool is an int subclass
        return None
    if not isinstance(value, (int, float)):
        return None
    f = float(value)
    # Local import to avoid a hard dependency on ``math`` at module
    # import time; ``math.isfinite`` rejects NaN and +/-Inf.
    import math
    if not math.isfinite(f):
        return None
    return f


def _build_annotation(entry: Dict[str, Any]) -> ExhibitAnnotation:
    """Project a single validated YAML exhibit entry into a dataclass.

    Pre-condition: ``entry`` has already been accepted by the validator
    (all required fields are present and the right types, pose/region
    are well-formed or absent, etc.).
    """
    pose: Optional[ExhibitPose] = None
    raw_pose = entry.get("pose")
    if isinstance(raw_pose, dict):
        x = _coerce_optional_float(raw_pose.get("x"))
        y = _coerce_optional_float(raw_pose.get("y"))
        if x is not None and y is not None:
            pose = ExhibitPose(
                x=x,
                y=y,
                yaw=_coerce_optional_float(raw_pose.get("yaw")),
            )

    region: Optional[ExhibitRegion] = None
    raw_region = entry.get("region")
    if isinstance(raw_region, dict):
        x_min = _coerce_optional_float(raw_region.get("x_min"))
        y_min = _coerce_optional_float(raw_region.get("y_min"))
        x_max = _coerce_optional_float(raw_region.get("x_max"))
        y_max = _coerce_optional_float(raw_region.get("y_max"))
        if None not in (x_min, y_min, x_max, y_max):
            region = ExhibitRegion(
                x_min=x_min,  # type: ignore[arg-type]
                y_min=y_min,  # type: ignore[arg-type]
                x_max=x_max,  # type: ignore[arg-type]
                y_max=y_max,  # type: ignore[arg-type]
            )

    raw_aliases = entry.get("aliases")
    if isinstance(raw_aliases, list):
        aliases: List[str] = [str(a) for a in raw_aliases if isinstance(a, str)]
    else:
        aliases = []

    description = entry.get("description")
    if description is not None and not isinstance(description, str):
        description = None

    raw_metadata = entry.get("metadata")
    if isinstance(raw_metadata, dict):
        metadata: Dict[str, Any] = dict(raw_metadata)
    else:
        metadata = {}

    return ExhibitAnnotation(
        id=str(entry["id"]),
        frame=str(entry["frame"]),
        label=str(entry["label"]),
        pose=pose,
        region=region,
        aliases=aliases,
        description=description,
        metadata=metadata,
    )


def load_annotations(
    semantic_map_path: Union[str, Path],
    schema_path: Optional[Union[str, Path]] = None,
) -> List[ExhibitAnnotation]:
    """Load and validate a semantic-map file, return exhibit annotations.

    Parameters
    ----------
    semantic_map_path:
        Path to the operator-authored ``semantic_map.yaml`` file.
    schema_path:
        Optional path to ``semantic_map.schema.yaml``. If omitted, the
        validator falls back to its built-in defaults (matching the
        schema shipped with the package).

    Returns
    -------
    list[ExhibitAnnotation]
        Annotations in declaration order, one per entry in the input
        file's ``exhibits`` list. The list is empty iff the file's
        ``exhibits`` list is empty.

    Raises
    ------
    SemanticMapError
        Raised verbatim from the validator when the file is missing,
        malformed, or violates any of the R1..R11 rules. This loader
        does not catch, rewrite, or downgrade validator errors.

    Notes
    -----
    The loader is deliberately a thin wrapper. All acceptance rules
    (duplicate IDs, bad frames, malformed pose/region, out-of-bounds,
    NaN/Inf, non-string required fields) live in the validator; this
    function only converts the validated YAML into a typed dataclass
    surface for downstream code.
    """
    semantic_map: SemanticMap = validate_semantic_map_file(
        semantic_map_path, schema_path
    )

    # ``semantic_map.raw`` is the validated YAML document. Iterate its
    # ``exhibits`` list in declaration order. The validator guarantees
    # the list contains exactly the entries that passed every rule,
    # but ``semantic_map.exhibit_ids`` only carries IDs, so we have to
    # walk the raw document to recover the full geometry.
    exhibits_doc = semantic_map.raw.get("exhibits", [])
    if not isinstance(exhibits_doc, list):
        # Defensive: the validator already raised on a non-list
        # ``exhibits`` value, so this branch should be unreachable.
        raise SemanticMapError(
            "[error] validator returned a non-list 'exhibits' block"
        )

    return [_build_annotation(entry) for entry in exhibits_doc]


__all__ = [
    "ExhibitAnnotation",
    "ExhibitPose",
    "ExhibitRegion",
    "load_annotations",
]
