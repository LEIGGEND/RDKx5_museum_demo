#!/usr/bin/env python3
"""Operator annotation script for the museum pointing selector.

This script is the v1 sanctioned way to edit the package's semantic
map. It supports three subcommands:

  * ``capture`` -- write/update a single exhibit entry.
  * ``drop``    -- remove an exhibit entry.
  * ``list``    -- print current entries in declaration order.

All writes go through
:func:`museum_pointing_selector.semantic_map_validator.validate_semantic_map_file`
before any byte hits disk. The frame is fixed to ``map`` and the
write is atomic (temp file + rename) so a crash or bad input can never
leave the workspace copy in a half-written state.

See ``docs/runbooks/run_museum_pointing_selector.md`` for the
operator workflow that drives this script. The annotation storage
path defaults to::

    /root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml

and the schema defaults to::

    /root/robot_ws/src/museum_pointing_selector/config/semantic_map.schema.yaml

Both are overridable via ``--semantic-map`` / ``--schema``.

Design notes
------------

* Pure-Python: no ``rclpy`` import, no ROS runtime dependency. The
  script is importable as a module so the unit tests in
  ``test/test_annotation_script.py`` can exercise the same code paths
  the CLI uses.
* The public functions (:func:`load_doc`, :func:`list_entries`,
  :func:`capture_entry`, :func:`drop_entry`) all return rich Python
  values and raise the validator's :class:`SemanticMapError` (or the
  script's :class:`AnnotateError`) on failure. The CLI is a thin
  argparse wrapper around them.
* Atomic write uses ``os.replace`` on a temp file in the same
  directory as the target, matching the runbook contract
  ("write to ``semantic_map.yaml.tmp`` in the same directory, then
  rename"). The temp file is cleaned up on any failure.
* Updates overwrite existing entries in place (declaration order is
  preserved); new entries are appended at the end of the
  ``exhibits`` list.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml

# ---------------------------------------------------------------------------
# Import path bootstrap.
#
# The Python package lives at <src_root>/museum_pointing_selector/
# (an ament_python layout), so ``src_root`` itself must be on
# ``sys.path`` for ``import museum_pointing_selector`` to succeed.
# The walk below locates that root by searching for the
# ``semantic_map_validator.py`` marker file in a few conventional
# locations; the first hit wins.
# ---------------------------------------------------------------------------

_SCRIPT_DIR = Path(__file__).resolve().parent
_CANDIDATE_ROOTS: List[Path] = [
    _SCRIPT_DIR.parent / "src" / "museum_pointing_selector",
    _SCRIPT_DIR.parent / "src",
    Path("/root/robot_ws/src/museum_pointing_selector"),
]
_MARKER = "semantic_map_validator.py"
_PACKAGE_PARENT: Optional[Path] = None
for _candidate in _CANDIDATE_ROOTS:
    if (_candidate / "museum_pointing_selector" / _MARKER).is_file():
        _PACKAGE_PARENT = _candidate
        break
if _PACKAGE_PARENT is None:
    _PACKAGE_PARENT = _SCRIPT_DIR.parent / "src" / "museum_pointing_selector"
if str(_PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_PARENT))

from museum_pointing_selector.semantic_map_validator import (  # noqa: E402
    SemanticMapError,
    validate_semantic_map_file,
)


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

#: Default semantic-map path. Overridable via ``--semantic-map``.
DEFAULT_SEMANTIC_MAP: str = (
    "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.yaml"
)

#: Default schema path. Overridable via ``--schema``.
DEFAULT_SCHEMA: str = (
    "/root/robot_ws/src/museum_pointing_selector/config/semantic_map.schema.yaml"
)

#: v1 frames are fixed to ``map``. The validator would reject anything
#: else, so the script hardcodes the value rather than exposing a CLI
#: flag that can never produce a useful result.
FIXED_FRAME: str = "map"

#: Top-level fields that the script preserves verbatim when reading
#: and rewriting a semantic-map file. The list is conservative: any
#: unknown top-level key the loader accepts is also passed through
#: (see :func:`load_doc`).
_PASSTHROUGH_TOP_LEVEL: Tuple[str, ...] = (
    "schema_version",
    "map_source",
    "bounds",
    "notes",
)


# ---------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------


class AnnotateError(ValueError):
    """Operator-input error that the validator cannot catch.

    Subclasses :class:`ValueError` so callers can catch broadly. The
    CLI maps this to exit code 2 (operator error). Validation
    failures from the package validator raise :class:`SemanticMapError`
    and are mapped to exit code 1.
    """


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _is_finite_number(value: Any) -> bool:
    """Return True iff ``value`` is a real, finite, scalar number.

    Booleans are explicitly rejected because ``bool`` is a subclass of
    ``int`` in Python. Strings are rejected. Mirrors the helper in
    :mod:`museum_pointing_selector.semantic_map_validator`.
    """
    if isinstance(value, bool):
        return False
    if not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value))


def _empty_doc() -> Dict[str, Any]:
    """Return a fresh, minimal, valid semantic-map document.

    Used when the target file does not yet exist so a first capture
    can build a valid doc from scratch.
    """
    return {
        "schema_version": "1.0.0",
        "exhibits": [],
    }


def _coerce_pose(values: Optional[Sequence[float]]) -> Optional[Dict[str, float]]:
    """Convert a CLI-style ``--pose`` value list into a pose dict.

    Accepts 2 values (``x y``) or 3 values (``x y yaw``). ``yaw`` is
    omitted from the resulting dict when not supplied. Raises
    :class:`AnnotateError` on the wrong arity or non-finite numbers.
    """
    if values is None:
        return None
    values = list(values)
    if len(values) == 2:
        x, y = values
        yaw: Optional[float] = None
    elif len(values) == 3:
        x, y, yaw = values
    else:
        raise AnnotateError(
            f"--pose expects 2 or 3 values (x y [yaw]), got {len(values)}"
        )
    for label, value in (("x", x), ("y", y)):
        if not _is_finite_number(value):
            raise AnnotateError(
                f"--pose {label}={value!r} must be a finite number"
            )
    pose: Dict[str, float] = {"x": float(x), "y": float(y)}
    if yaw is not None:
        if not _is_finite_number(yaw):
            raise AnnotateError(
                f"--pose yaw={yaw!r} must be a finite number"
            )
        pose["yaw"] = float(yaw)
    return pose


def _coerce_region(
    values: Optional[Sequence[float]],
) -> Optional[Dict[str, float]]:
    """Convert a CLI-style ``--region`` value list into a region dict.

    Accepts exactly 4 values (``x_min y_min x_max y_max``). Raises
    :class:`AnnotateError` on the wrong arity or non-finite numbers.
    """
    if values is None:
        return None
    values = list(values)
    if len(values) != 4:
        raise AnnotateError(
            "--region expects exactly 4 values "
            f"(x_min y_min x_max y_max), got {len(values)}"
        )
    x_min, y_min, x_max, y_max = values
    for label, value in (
        ("x_min", x_min),
        ("y_min", y_min),
        ("x_max", x_max),
        ("y_max", y_max),
    ):
        if not _is_finite_number(value):
            raise AnnotateError(
                f"--region {label}={value!r} must be a finite number"
            )
    return {
        "x_min": float(x_min),
        "y_min": float(y_min),
        "x_max": float(x_max),
        "y_max": float(y_max),
    }


# ---------------------------------------------------------------------------
# Doc / entry builders
# ---------------------------------------------------------------------------


def _build_entry(
    exhibit_id: str,
    *,
    pose: Optional[Dict[str, float]],
    region: Optional[Dict[str, float]],
    label: Optional[str],
    description: Optional[str],
    aliases: Optional[List[str]],
    existing: Optional[Dict[str, Any]],
) -> Dict[str, Any]:
    """Assemble the new exhibit entry.

    On update, optional fields the caller did not explicitly
    override are preserved from ``existing`` so the operator does not
    lose ``label`` / ``description`` / ``aliases`` / ``metadata`` on
    every geometry touch-up. On a fresh entry, ``label`` defaults to
    the exhibit id and the other optional fields are omitted.
    """
    entry: Dict[str, Any] = {
        "id": exhibit_id,
        "frame": FIXED_FRAME,
    }

    # Record which optional fields were explicitly set by the caller.
    explicit = {
        "label": label is not None,
        "description": description is not None,
        "aliases": aliases is not None,
    }

    if existing:
        for key in (
            "label",
            "description",
            "aliases",
            "metadata",
            "pose",
            "region",
        ):
            if not explicit.get(key, False) and key in existing:
                entry[key] = existing[key]

    if explicit["label"]:
        entry["label"] = label
    elif "label" not in entry:
        # Default for new entries: use the id as the label.
        entry["label"] = exhibit_id
    if explicit["description"]:
        entry["description"] = description
    if explicit["aliases"]:
        entry["aliases"] = list(aliases)
    if pose is not None:
        entry["pose"] = dict(pose)
    if region is not None:
        entry["region"] = dict(region)
    return entry


def _replace_or_append(
    exhibits: List[Dict[str, Any]],
    new_entry: Dict[str, Any],
) -> Tuple[List[Dict[str, Any]], bool]:
    """Return a new exhibits list with ``new_entry`` substituted for
    any existing entry sharing the same id; append at the end if
    none is found. Returns the new list and a ``replaced`` flag.
    Declaration order is preserved: existing entries keep their slot.
    """
    target_id = new_entry["id"]
    out: List[Dict[str, Any]] = []
    replaced = False
    for entry in exhibits:
        if entry.get("id") == target_id and not replaced:
            out.append(new_entry)
            replaced = True
        else:
            out.append(entry)
    if not replaced:
        out.append(new_entry)
    return out, replaced


# ---------------------------------------------------------------------------
# Atomic write
# ---------------------------------------------------------------------------


def _atomic_write_yaml(path: str | Path, doc: Dict[str, Any]) -> None:
    """Write ``doc`` to ``path`` atomically.

    The temp file lives in the same directory as the target and is
    renamed into place via ``os.replace`` (atomic on POSIX). On any
    failure the temp file is cleaned up so the workspace is never
    left with a dangling ``.tmp`` file.
    """
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)

    # The runbook contract is "write to semantic_map.yaml.tmp in the
    # same directory, then rename". A single fixed name is fine for
    # the v1 single-operator workflow; if two scripts race, the last
    # ``os.replace`` wins and the operator can re-run.
    tmp_path = target.with_suffix(target.suffix + ".tmp")
    if tmp_path.exists():
        # Defensive cleanup: a previous crashed run may have left the
        # file behind. Removing it first guarantees we do not silently
        # follow an unrelated inode.
        try:
            tmp_path.unlink()
        except OSError:
            pass

    fd = os.open(str(tmp_path), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            yaml.safe_dump(
                doc,
                fh,
                allow_unicode=True,
                sort_keys=False,
                default_flow_style=False,
                width=4096,
            )
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(str(tmp_path), str(target))
    except BaseException:
        # Best-effort cleanup on any failure (including KeyboardInterrupt
        # and SystemExit, which subclass BaseException).
        try:
            tmp_path.unlink()
        except OSError:
            pass
        raise


# Suppress the unused-import warning for tempfile; we used to use it
# for mkstemp and may need it again for the validation-by-temp-file
# path. Cheap to keep, but a single explicit import is fine.
_ = tempfile  # noqa: F841


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------


def load_doc(
    semantic_map_path: str | Path,
    schema_path: Optional[str | Path] = None,
) -> Dict[str, Any]:
    """Load and validate a semantic-map file as a mutable dict.

    If the file does not exist, an empty (but valid) doc is returned
    so a first capture can succeed without first creating a stub
    file. The returned dict is always safe to mutate; top-level
    fields other than ``exhibits`` are passed through unchanged.
    """
    p = Path(semantic_map_path)
    if not p.exists():
        return _empty_doc()

    sm = validate_semantic_map_file(str(p), schema_path)
    doc = sm.raw if isinstance(sm.raw, dict) else _empty_doc()
    if "exhibits" not in doc or not isinstance(doc.get("exhibits"), list):
        doc["exhibits"] = []
    return doc


def list_entries(
    semantic_map_path: str | Path,
    schema_path: Optional[str | Path] = None,
) -> List[Dict[str, Any]]:
    """Return the ``exhibits`` list in declaration order.

    Empty when the file is missing or has no entries. Each entry is a
    raw dict from the YAML document.
    """
    doc = load_doc(semantic_map_path, schema_path)
    return list(doc["exhibits"])


def _validate_doc(
    doc: Dict[str, Any], schema_path: Optional[str | Path]
) -> None:
    """Validate ``doc`` against the schema. Raises :class:`SemanticMapError`."""
    # We round-trip through a temp file because the package validator
    # exposes a file-path public API; the in-memory variant is private.
    fd, tmp_name = tempfile.mkstemp(prefix="_annotate_validate_", suffix=".yaml")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            yaml.safe_dump(
                doc,
                fh,
                allow_unicode=True,
                sort_keys=False,
                default_flow_style=False,
                width=4096,
            )
        validate_semantic_map_file(tmp_name, schema_path)
    finally:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass


def capture_entry(
    exhibit_id: str,
    *,
    semantic_map_path: str | Path,
    schema_path: Optional[str | Path] = None,
    pose: Optional[Dict[str, float]] = None,
    region: Optional[Dict[str, float]] = None,
    label: Optional[str] = None,
    description: Optional[str] = None,
    aliases: Optional[List[str]] = None,
) -> Dict[str, Any]:
    """Add or update a single exhibit entry, validating before write.

    Parameters
    ----------
    exhibit_id:
        Unique exhibit id. Must be a non-empty string; the validator
        enforces ``^[a-z0-9_]+$`` on save.
    semantic_map_path:
        Path to the target ``semantic_map.yaml`` file.
    schema_path:
        Optional path to ``semantic_map.schema.yaml`` (defaults to the
        validator's built-in defaults if omitted).
    pose:
        Optional ``{"x": float, "y": float, "yaw": float?}`` dict.
    region:
        Optional ``{"x_min", "y_min", "x_max", "y_max"}`` dict.
    label, description, aliases:
        Optional override fields. When supplied on an update, the
        existing values are replaced. When omitted, the existing
        values (if any) are preserved.

    Returns
    -------
    dict
        The new/updated entry dict as it was written to disk.

    Raises
    ------
    AnnotateError
        Empty ``exhibit_id`` or neither ``pose`` nor ``region`` given.
    SemanticMapError
        Validation failed. The file on disk is **not** modified.
    OSError
        The file could not be written (permissions, missing parent
        directory that could not be created, etc.). The file on disk
        is **not** modified.
    """
    if not isinstance(exhibit_id, str) or not exhibit_id.strip():
        raise AnnotateError("--exhibit-id must be a non-empty string")
    if pose is None and region is None:
        raise AnnotateError(
            "at least one of --pose or --region must be supplied"
        )

    doc = load_doc(semantic_map_path, schema_path)
    exhibits = doc["exhibits"]

    existing = next(
        (e for e in exhibits if e.get("id") == exhibit_id),
        None,
    )

    new_entry = _build_entry(
        exhibit_id=exhibit_id,
        pose=pose,
        region=region,
        label=label,
        description=description,
        aliases=aliases,
        existing=existing,
    )

    new_exhibits, _replaced = _replace_or_append(exhibits, new_entry)
    doc["exhibits"] = new_exhibits

    # Validate before any byte touches disk.
    _validate_doc(doc, schema_path)

    # Atomic write.
    _atomic_write_yaml(semantic_map_path, doc)

    return new_entry


def drop_entry(
    exhibit_id: str,
    *,
    semantic_map_path: str | Path,
    schema_path: Optional[str | Path] = None,
) -> bool:
    """Remove the entry with the given id, validating before write.

    Returns
    -------
    bool
        Always ``True`` on success.

    Raises
    ------
    AnnotateError
        Empty ``exhibit_id`` or the id is not present in the file.
    SemanticMapError
        Validation failed. The file on disk is **not** modified.
    """
    if not isinstance(exhibit_id, str) or not exhibit_id.strip():
        raise AnnotateError("--exhibit-id must be a non-empty string")

    doc = load_doc(semantic_map_path, schema_path)
    exhibits = doc["exhibits"]

    new_exhibits = [e for e in exhibits if e.get("id") != exhibit_id]
    if len(new_exhibits) == len(exhibits):
        raise AnnotateError(
            f"exhibit-id {exhibit_id!r} not found in semantic map"
        )
    doc["exhibits"] = new_exhibits

    _validate_doc(doc, schema_path)
    _atomic_write_yaml(semantic_map_path, doc)
    return True


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="museum_pointing_annotate",
        description=(
            "Operator annotation script for the museum pointing "
            "selector. Subcommands: capture, drop, list."
        ),
    )
    parser.add_argument(
        "--semantic-map",
        default=DEFAULT_SEMANTIC_MAP,
        help=(
            "Path to the semantic_map.yaml file. "
            "Default: %(default)s"
        ),
    )
    parser.add_argument(
        "--schema",
        default=DEFAULT_SCHEMA,
        help=(
            "Path to the semantic_map.schema.yaml file. "
            "Default: %(default)s"
        ),
    )

    sub = parser.add_subparsers(dest="command", required=True)

    cap = sub.add_parser(
        "capture",
        help="Capture or update an exhibit annotation.",
    )
    cap.add_argument(
        "--exhibit-id",
        required=True,
        help="Unique exhibit id (lowercase alphanumerics and underscores).",
    )
    cap.add_argument(
        "--pose",
        nargs="*",
        type=float,
        metavar="X Y [YAW]",
        help=(
            "2D pose in map frame: 'x y' (no yaw) or 'x y yaw'. "
            "At least one of --pose or --region is required."
        ),
    )
    cap.add_argument(
        "--region",
        nargs=4,
        type=float,
        metavar=("X_MIN", "Y_MIN", "X_MAX", "Y_MAX"),
        help="Axis-aligned region in map frame.",
    )
    cap.add_argument(
        "--label",
        default=None,
        help="Human-readable label (defaults to the exhibit id on new entries).",
    )
    cap.add_argument(
        "--description",
        default=None,
        help="Free-form description (preserved on update if omitted).",
    )
    cap.add_argument(
        "--alias",
        action="append",
        default=None,
        help="Alias for the exhibit (repeatable; preserved on update if omitted).",
    )

    drop = sub.add_parser(
        "drop",
        help="Remove an exhibit annotation.",
    )
    drop.add_argument(
        "--exhibit-id",
        required=True,
        help="Exhibit id to remove.",
    )

    sub.add_parser(
        "list",
        help="Print all exhibit annotations in declaration order.",
    )

    return parser


def _format_entry(entry: Dict[str, Any]) -> str:
    """Format a single entry for ``list`` output.

    Compact one-line form so an operator can scan a dozen exhibits
    in a terminal. The fields shown are exactly the ones an operator
    needs to verify a capture.
    """
    parts: List[str] = [
        f"id={entry.get('id')!r}",
        f"frame={entry.get('frame')!r}",
        f"label={entry.get('label')!r}",
    ]
    pose = entry.get("pose")
    if isinstance(pose, dict):
        if "yaw" in pose and pose["yaw"] is not None:
            parts.append(
                f"pose=(x={pose['x']}, y={pose['y']}, yaw={pose['yaw']})"
            )
        else:
            parts.append(f"pose=(x={pose['x']}, y={pose['y']})")
    region = entry.get("region")
    if isinstance(region, dict):
        parts.append(
            "region=("
            f"x_min={region['x_min']}, y_min={region['y_min']}, "
            f"x_max={region['x_max']}, y_max={region['y_max']}"
            ")"
        )
    aliases = entry.get("aliases")
    if aliases:
        parts.append(f"aliases={aliases}")
    return " ".join(parts)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)

    try:
        if args.command == "capture":
            pose = _coerce_pose(args.pose)
            region = _coerce_region(args.region)
            new_entry = capture_entry(
                exhibit_id=args.exhibit_id,
                semantic_map_path=args.semantic_map,
                schema_path=args.schema,
                pose=pose,
                region=region,
                label=args.label,
                description=args.description,
                aliases=args.alias,
            )
            print(
                f"OK: captured exhibit-id={new_entry['id']!r} "
                f"in {args.semantic_map}"
            )
            return 0
        if args.command == "drop":
            drop_entry(
                exhibit_id=args.exhibit_id,
                semantic_map_path=args.semantic_map,
                schema_path=args.schema,
            )
            print(
                f"OK: dropped exhibit-id={args.exhibit_id!r} "
                f"from {args.semantic_map}"
            )
            return 0
        if args.command == "list":
            entries = list_entries(args.semantic_map, args.schema)
            for entry in entries:
                print(_format_entry(entry))
            return 0
        # Required=True on the subparsers guarantees a known command,
        # but be defensive in case argparse is ever relaxed.
        parser.error(f"unknown command: {args.command}")
        return 2  # unreachable
    except AnnotateError as exc:
        print(f"[error] {exc}", file=sys.stderr)
        return 2
    except SemanticMapError as exc:
        print(
            f"[error] semantic map validation failed, "
            f"no changes written: {exc}",
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    sys.exit(main())
