"""Semantic map validator for the museum pointing selector.

This module is the executable form of the schema declared in
``config/semantic_map.schema.yaml``. It is intentionally pure-Python
(no ``rclpy`` dependency) so it can be:

  * imported by task-5's annotation loader,
  * called as a CLI by task-2 evidence scripts, and
  * unit-tested without a ROS runtime.

Validation rules
----------------

The validator is deterministic. For every rule it either passes silently
or contributes a human-readable line to a list of errors. The semantic-map
file is accepted iff the error list is empty.

The numbered rules below match ``config/semantic_map.schema.yaml``.

  R1  The YAML must parse. A missing or malformed file raises
      ``SemanticMapError`` and is rejected outright.
  R2  The top-level document must contain an ``exhibits`` key whose value
      is a list. Anything else is rejected.
  R3  Each exhibit entry must contain ``id``, ``frame``, ``label`` as
      non-empty strings.
  R4  Exhibit ``id`` values must be unique across the document. The
      first duplicate is reported explicitly.
  R5  Each ``id`` must match the configured ``id_pattern`` (default
      ``^[a-z0-9_]+$``). Empty or upper-case IDs are rejected.
  R6  Each ``frame`` must be in the configured ``allowed_frames`` set.
  R7  Each entry must declare at least one of ``pose`` or ``region``.
  R8  ``pose`` (if present) must contain finite numeric ``x`` and ``y``;
      ``yaw`` is optional but, when present, must be finite.
  R9  ``region`` (if present) must contain finite
      ``x_min, y_min, x_max, y_max`` with ``x_min <= x_max`` and
      ``y_min <= y_max``.
  R10 All numeric coordinates must be finite (no NaN, no +/-Inf, no
      ``None``, no booleans).
  R11 All ``x``/``y`` values must lie within the configured ``bounds``.
      Bounds default to the museum_map.yaml-derived rectangle
      ``x in [-6.65, 6.45], y in [-8.20, 2.30]`` and may be overridden
      via a top-level ``bounds:`` block in the semantic-map file.

Usage
-----

Programmatic:

    >>> from museum_pointing_selector.semantic_map_validator import (
    ...     validate_semantic_map_file, SemanticMapError,
    ... )
    >>> result = validate_semantic_map_file(
    ...     "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml"
    ... )
    >>> result.exhibit_ids
    ['exhibit_001', 'exhibit_002', 'exhibit_003']

CLI:

    $ python3 -m museum_pointing_selector.semantic_map_validator \\
          --semantic-map /path/to/semantic_map.yaml \\
          --schema /path/to/semantic_map.schema.yaml
    OK: 3 exhibit(s) parsed, 0 error(s).

The CLI exits ``0`` on success and ``1`` on any validation failure, so it
is suitable as a CI / colcon-build prerequisite check.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml


# ---------------------------------------------------------------------------
# Defaults. The schema YAML can override every value below.
# ---------------------------------------------------------------------------

DEFAULT_ALLOWED_FRAMES: Tuple[str, ...] = (
    "map",
    "odom",
    "base_link",
    "base_footprint",
    "camera_link",
)
DEFAULT_ID_PATTERN: str = r"^[a-z0-9_]+$"

# Map bounds derived from src/originbot_navigation/maps/museum_map.yaml:
#   origin:    [-6.65, -8.2, 0]
#   resolution 0.05 m/px
#   image:     262 x 210 px  =>  13.10 m x 10.50 m
#   => world x in [-6.65, 6.45], y in [-8.20, 2.30]
DEFAULT_BOUNDS: Dict[str, float] = {
    "x_min": -6.65,
    "y_min": -8.20,
    "x_max":  6.45,
    "y_max":  2.30,
}
DEFAULT_BOUNDS_FRAME: str = "map"

REQUIRED_FIELDS: Tuple[str, ...] = ("id", "frame", "label")
POSE_REQUIRED: Tuple[str, ...] = ("x", "y")
POSE_OPTIONAL: Tuple[str, ...] = ("yaw",)
REGION_REQUIRED: Tuple[str, ...] = ("x_min", "y_min", "x_max", "y_max")


# ---------------------------------------------------------------------------
# Public exception + result types
# ---------------------------------------------------------------------------


class SemanticMapError(ValueError):
    """Raised when a semantic-map file cannot be parsed or fails validation.

    The exception message lists every validation error separated by
    newlines, prefixed by ``[error] ``. This format is stable so the
    evidence scripts can grep against it.
    """


@dataclass
class SemanticMap:
    """Validated semantic-map document.

    Attributes
    ----------
    exhibit_ids:
        Exhibit IDs in declaration order, guaranteed unique and pattern
        compliant.
    bounds:
        Effective bounds applied to all coordinates (``x_min``,
        ``y_min``, ``x_max``, ``y_max``).
    schema_version:
        The ``schema_version`` field of the document if present.
    raw:
        The full validated YAML document (post-coercion of ``bounds``).
    """

    exhibit_ids: List[str] = field(default_factory=list)
    bounds: Dict[str, float] = field(default_factory=dict)
    schema_version: Optional[str] = None
    raw: Dict[str, Any] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _is_finite_number(value: Any) -> bool:
    """Return True iff ``value`` is a real, finite, scalar number.

    Booleans are explicitly rejected because ``bool`` is a subclass of
    ``int`` in Python. Strings are rejected; the YAML must already have
    deserialised numerics to native ``int``/``float``.
    """
    if isinstance(value, bool):
        return False
    if not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value))


def _coerce_number(value: Any) -> Optional[float]:
    if _is_finite_number(value):
        return float(value)
    return None


def _read_yaml(path: Path) -> Any:
    """Strict YAML loader; raises ``SemanticMapError`` on any failure."""
    if not path.exists():
        raise SemanticMapError(f"[error] file not found: {path}")
    try:
        with path.open("r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise SemanticMapError(f"[error] YAML parse error in {path}: {exc}") from exc
    return data


def _merge_bounds(
    schema_bounds: Optional[Dict[str, Any]],
    doc_bounds: Optional[Dict[str, Any]],
) -> Dict[str, Any]:
    """Resolve the effective bounds dict from schema + document overrides."""
    merged: Dict[str, Any] = dict(DEFAULT_BOUNDS)
    merged["frame"] = DEFAULT_BOUNDS_FRAME
    if isinstance(schema_bounds, dict):
        for key in DEFAULT_BOUNDS:
            if key in schema_bounds and _is_finite_number(schema_bounds[key]):
                merged[key] = float(schema_bounds[key])
        if "frame" in schema_bounds and isinstance(schema_bounds["frame"], str):
            merged["frame"] = schema_bounds["frame"]
    if isinstance(doc_bounds, dict):
        for key in DEFAULT_BOUNDS:
            if key in doc_bounds and _is_finite_number(doc_bounds[key]):
                merged[key] = float(doc_bounds[key])
        if "frame" in doc_bounds and isinstance(doc_bounds["frame"], str):
            merged["frame"] = doc_bounds["frame"]
    return merged


def _check_within_x(value: float, bounds: Dict[str, Any]) -> bool:
    return bounds["x_min"] <= value <= bounds["x_max"]


def _check_within_y(value: float, bounds: Dict[str, Any]) -> bool:
    return bounds["y_min"] <= value <= bounds["y_max"]


# ---------------------------------------------------------------------------
# Schema loader
# ---------------------------------------------------------------------------


@dataclass
class _Schema:
    """Internal resolved schema parameters."""

    allowed_frames: Tuple[str, ...] = DEFAULT_ALLOWED_FRAMES
    id_pattern: str = DEFAULT_ID_PATTERN
    bounds: Dict[str, Any] = field(
        default_factory=lambda: dict(DEFAULT_BOUNDS, frame=DEFAULT_BOUNDS_FRAME)
    )
    source: str = "<defaults>"


def _load_schema(path: Optional[Path]) -> _Schema:
    if path is None:
        return _Schema()
    if not path.exists():
        # Missing schema file is not fatal: the validator falls back to
        # defaults. This keeps the loader usable during the early stages
        # of operator bring-up. A warning is printed so the issue is
        # visible in CI logs.
        print(
            f"[warn] schema file not found at {path}, using defaults",
            file=sys.stderr,
        )
        return _Schema(source=str(path))
    data = _read_yaml(path)
    if not isinstance(data, dict):
        # A schema file must be a mapping; anything else is malformed.
        raise SemanticMapError(
            f"[error] schema file must be a YAML mapping, got {type(data).__name__}"
        )
    schema = _Schema(source=str(path))

    allowed = data.get("allowed_frames")
    if isinstance(allowed, list) and all(isinstance(x, str) for x in allowed):
        schema.allowed_frames = tuple(allowed)

    id_pattern = data.get("id_pattern")
    if isinstance(id_pattern, str) and id_pattern:
        schema.id_pattern = id_pattern

    schema.bounds = _merge_bounds(data.get("default_bounds"), None)
    return schema


# ---------------------------------------------------------------------------
# Validator core
# ---------------------------------------------------------------------------


def _validate_entry(
    index: int,
    entry: Any,
    schema: _Schema,
    bounds: Dict[str, Any],
    seen_ids: Dict[str, int],
    errors: List[str],
) -> Optional[str]:
    """Validate a single exhibit entry. Return the resolved id, if any."""
    prefix = f"exhibits[{index}]"

    if not isinstance(entry, dict):
        errors.append(f"{prefix} must be a mapping, got {type(entry).__name__}")
        return None

    # R3: required string fields.
    for field_name in REQUIRED_FIELDS:
        if field_name not in entry:
            errors.append(f"{prefix}.{field_name} is required")
            continue
        value = entry[field_name]
        if not isinstance(value, str) or not value.strip():
            errors.append(
                f"{prefix}.{field_name} must be a non-empty string, got {value!r}"
            )

    if not all(isinstance(entry.get(f), str) and entry.get(f) for f in REQUIRED_FIELDS):
        # Cannot continue without the required string fields being valid.
        return None

    # R5: id pattern.
    exhibit_id = entry["id"]
    if not re.match(schema.id_pattern, exhibit_id):
        errors.append(
            f"{prefix}.id {exhibit_id!r} does not match pattern {schema.id_pattern!r}"
        )
        return None  # cannot reliably use this id downstream.

    # R4: duplicate ids (report first duplicate only, but track all).
    if exhibit_id in seen_ids:
        errors.append(
            f"{prefix}.id {exhibit_id!r} is a duplicate of "
            f"exhibits[{seen_ids[exhibit_id]}].id"
        )
        return None
    seen_ids[exhibit_id] = index

    # R6: allowed frames.
    frame = entry["frame"]
    if frame not in schema.allowed_frames:
        errors.append(
            f"{prefix}.frame {frame!r} is not in allowed_frames "
            f"{list(schema.allowed_frames)}"
        )

    # R7: at least one of pose/region.
    has_pose = "pose" in entry
    has_region = "region" in entry
    if not has_pose and not has_region:
        errors.append(
            f"{prefix} must declare at least one of 'pose' or 'region'"
        )

    # R8: pose shape.
    if has_pose:
        pose = entry["pose"]
        if not isinstance(pose, dict):
            errors.append(f"{prefix}.pose must be a mapping")
        else:
            for sub in POSE_REQUIRED:
                v = pose.get(sub)
                if not _is_finite_number(v):
                    errors.append(
                        f"{prefix}.pose.{sub} must be a finite number, got {v!r}"
                    )
            for sub in POSE_OPTIONAL:
                if sub in pose and not _is_finite_number(pose[sub]):
                    errors.append(
                        f"{prefix}.pose.{sub} must be a finite number, got {pose[sub]!r}"
                    )
            # R10+R11: in-bounds for x/y when present.
            if _is_finite_number(pose.get("x")) and not _check_within_x(
                float(pose["x"]), bounds
            ):
                errors.append(
                    f"{prefix}.pose.x={pose['x']} is out of bounds "
                    f"x[{bounds['x_min']}, {bounds['x_max']}]"
                )
            if _is_finite_number(pose.get("y")) and not _check_within_y(
                float(pose["y"]), bounds
            ):
                errors.append(
                    f"{prefix}.pose.y={pose['y']} is out of bounds "
                    f"y[{bounds['y_min']}, {bounds['y_max']}]"
                )

    # R9: region shape.
    if has_region:
        region = entry["region"]
        if not isinstance(region, dict):
            errors.append(f"{prefix}.region must be a mapping")
        else:
            coords: Dict[str, Any] = {}
            for sub in REGION_REQUIRED:
                v = region.get(sub)
                if not _is_finite_number(v):
                    errors.append(
                        f"{prefix}.region.{sub} must be a finite number, got {v!r}"
                    )
                else:
                    coords[sub] = float(v)
            if set(REGION_REQUIRED).issubset(coords):
                if coords["x_min"] > coords["x_max"]:
                    errors.append(
                        f"{prefix}.region.x_min ({coords['x_min']}) "
                        f"must be <= x_max ({coords['x_max']})"
                    )
                if coords["y_min"] > coords["y_max"]:
                    errors.append(
                        f"{prefix}.region.y_min ({coords['y_min']}) "
                        f"must be <= y_max ({coords['y_max']})"
                    )
                # R11: in-bounds for each edge of the rectangle.
                for edge, axis_check in (
                    ("x_min", _check_within_x),
                    ("x_max", _check_within_x),
                    ("y_min", _check_within_y),
                    ("y_max", _check_within_y),
                ):
                    if not axis_check(coords[edge], bounds):
                        lo, hi = (
                            (bounds["x_min"], bounds["x_max"])
                            if edge.startswith("x")
                            else (bounds["y_min"], bounds["y_max"])
                        )
                        errors.append(
                            f"{prefix}.region.{edge}={coords[edge]} "
                            f"is out of bounds [{lo}, {hi}]"
                        )

    # Optional `aliases`: must be a list of strings if present.
    if "aliases" in entry:
        aliases = entry["aliases"]
        if not isinstance(aliases, list) or not all(
            isinstance(a, str) and a for a in aliases
        ):
            errors.append(
                f"{prefix}.aliases must be a list of non-empty strings"
            )

    # Optional `description`: must be a string if present.
    if "description" in entry and not isinstance(entry["description"], str):
        errors.append(f"{prefix}.description must be a string")

    return exhibit_id


def _validate_document(
    document: Any,
    schema: _Schema,
) -> SemanticMap:
    """Apply all numbered rules to a parsed YAML document."""
    errors: List[str] = []

    if not isinstance(document, dict):
        errors.append(
            f"[error] top-level document must be a YAML mapping, "
            f"got {type(document).__name__}"
        )
        raise SemanticMapError("\n".join(errors))

    # R2: `exhibits` must be a list.
    exhibits = document.get("exhibits")
    if exhibits is None:
        errors.append("[error] missing required top-level key 'exhibits'")
        raise SemanticMapError("\n".join(errors))
    if not isinstance(exhibits, list):
        errors.append(
            f"[error] 'exhibits' must be a list, got {type(exhibits).__name__}"
        )
        raise SemanticMapError("\n".join(errors))

    # Bounds may be overridden by the document. We resolve them here so
    # every coordinate check uses the same authoritative rectangle.
    bounds = _merge_bounds(
        {"frame": schema.bounds.get("frame", DEFAULT_BOUNDS_FRAME),
         **{k: v for k, v in schema.bounds.items() if k != "frame"}},
        document.get("bounds"),
    )

    seen_ids: Dict[str, int] = {}
    ids: List[str] = []
    for index, entry in enumerate(exhibits):
        resolved = _validate_entry(
            index, entry, schema, bounds, seen_ids, errors
        )
        if resolved is not None and resolved not in ids:
            ids.append(resolved)

    schema_version = document.get("schema_version")
    if schema_version is not None and not isinstance(schema_version, str):
        errors.append(
            f"[error] top-level 'schema_version' must be a string, "
            f"got {type(schema_version).__name__}"
        )
        schema_version = None

    if errors:
        raise SemanticMapError("\n".join(errors))

    return SemanticMap(
        exhibit_ids=ids,
        bounds=bounds,
        schema_version=schema_version,
        raw=document,
    )


# ---------------------------------------------------------------------------
# Public entry points
# ---------------------------------------------------------------------------


def validate_semantic_map(
    document: Any,
    schema: Optional[_Schema] = None,
) -> SemanticMap:
    """Validate an already-parsed YAML document.

    Raises ``SemanticMapError`` if any rule fails. The exception message
    is a newline-joined list of ``[error] ...`` lines.
    """
    if schema is None:
        schema = _Schema()
    return _validate_document(document, schema)


def validate_semantic_map_file(
    semantic_map_path: str | Path,
    schema_path: Optional[str | Path] = None,
) -> SemanticMap:
    """Load and validate a semantic-map YAML file on disk.

    Convenience wrapper used by both task-5 (loader) and task-2 (evidence
    scripts).
    """
    sm_path = Path(semantic_map_path)
    sc_path = Path(schema_path) if schema_path is not None else None
    schema = _load_schema(sc_path)
    document = _read_yaml(sm_path)
    return _validate_document(document, schema)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="museum_pointing_selector.semantic_map_validator",
        description=(
            "Validate an operator-authored exhibit semantic-map YAML file "
            "against config/semantic_map.schema.yaml."
        ),
    )
    parser.add_argument(
        "--semantic-map",
        required=True,
        help="Path to the exhibit semantic-map YAML file.",
    )
    parser.add_argument(
        "--schema",
        default=None,
        help=(
            "Optional path to semantic_map.schema.yaml. "
            "If omitted, schema defaults are used."
        ),
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    try:
        result = validate_semantic_map_file(args.semantic_map, args.schema)
    except SemanticMapError as exc:
        # Errors are already prefixed with "[error] " in the validator.
        print(str(exc), file=sys.stderr)
        return 1
    bounds = result.bounds
    print(
        f"OK: {len(result.exhibit_ids)} exhibit(s) parsed, "
        f"0 error(s). "
        f"schema_version={result.schema_version!r} "
        f"bounds=x[{bounds['x_min']:.2f},{bounds['x_max']:.2f}] "
        f"y[{bounds['y_min']:.2f},{bounds['y_max']:.2f}] "
        f"frame={bounds.get('frame')!r}"
    )
    print("ids:")
    for exhibit_id in result.exhibit_ids:
        print(f"  - {exhibit_id}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
