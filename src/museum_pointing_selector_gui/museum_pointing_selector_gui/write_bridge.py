"""Save / reload bridge for the museum pointing selector GUI.

This module is the only place in the GUI package that is allowed to
write the ``semantic_map.yaml`` file. It connects the in-memory
:class:`~museum_pointing_selector_gui.staged_state.model.AnnotationState`
owned by the GUI to:

  * the package validator
    (:func:`museum_pointing_selector.semantic_map_validator.validate_semantic_map_file`),
  * the same temp-file-then-``os.replace`` atomic write contract that
    :func:`scripts.museum_pointing_annotate._atomic_write_yaml` uses
    (so a crash or bad input can never leave the workspace copy in a
    half-written state).

Design contract
---------------

* **Reuse, do not fork.** Validation is delegated verbatim to the
  existing :func:`validate_semantic_map_file`. The atomic-write
  contract mirrors ``scripts/museum_pointing_annotate.py:333`` --
  write to a temp file in the same directory, ``os.replace`` into
  place, clean up on any failure. There is no second persistence
  implementation here.
* **Validate before commit.** The staged document is dumped to a
  temp file, validated, and only then renamed onto the target path.
  No byte of a malformed document ever lands on the operator's
  ``semantic_map.yaml``.
* **Staged state is sacred on failure.** When validation or the
  atomic rename fails, :meth:`WriteBridge.save` returns a
  :class:`SaveResult` with ``success=False`` and leaves
  :class:`AnnotationState` untouched. The operator keeps their
  edits and can fix and retry.
* **Reload is intentional.** :meth:`WriteBridge.reload` is the GUI's
  "discard my staged edits and re-read from disk" affordance. It
  invokes :meth:`AnnotationState.load_from_file`, which by
  construction replaces both the original and staged snapshots
  with fresh deep copies taken from disk.
* **Snapshot is updated on save.** When the write succeeds,
  :class:`AnnotationState` ``original_file_mtime``,
  ``original_file_hash`` and ``current_exhibits`` are refreshed so
  :meth:`AnnotationState.is_dirty` and
  :meth:`AnnotationState.has_conflict` return ``False`` and the
  GUI does not flag the freshly-saved file as either dirty or
  externally modified.
"""

from __future__ import annotations

import copy
import hashlib
import os
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

import yaml

from museum_pointing_selector.semantic_map_validator import (
    SemanticMapError,
    validate_semantic_map_file,
)

from .staged_state import AnnotationState


# ---------------------------------------------------------------------------
# Result dataclasses
# ---------------------------------------------------------------------------


@dataclass
class SaveResult:
    """Outcome of a :meth:`WriteBridge.save` call.

    Attributes
    ----------
    success:
        ``True`` iff the staged document was validated, atomically
        written, and the state's on-disk snapshot was refreshed.
    errors:
        Human-readable error lines. Empty on success. On validation
        failure the strings come straight from
        :class:`SemanticMapError` and are already prefixed with
        ``[error] `` so the GUI's error dialog can render them as-is.
    file_written:
        ``True`` iff the target file was actually replaced by a
        freshly-validated atomic rename. Always ``False`` when
        ``success`` is ``False``; equal to ``success`` otherwise.
    """

    success: bool
    errors: List[str] = field(default_factory=list)
    file_written: bool = False


@dataclass
class ReloadResult:
    """Outcome of a :meth:`WriteBridge.reload` call.

    Attributes
    ----------
    success:
        ``True`` iff the state was successfully reloaded from disk
        (i.e. :meth:`AnnotationState.load_from_file` returned
        without raising).
    errors:
        Human-readable error lines. Empty on success. On failure the
        string describes the underlying OSError / ValueError /
        ``yaml.YAMLError`` that prevented the reload.
    file_reloaded:
        ``True`` iff the state was refreshed from disk. Always
        ``False`` when ``success`` is ``False``; equal to
        ``success`` otherwise.
    """

    success: bool
    errors: List[str] = field(default_factory=list)
    file_reloaded: bool = False


# ---------------------------------------------------------------------------
# Bridge
# ---------------------------------------------------------------------------


class WriteBridge:
    """Validate-then-commit bridge between staged state and the on-disk file.

    The bridge is intentionally stateless beyond the optional
    ``schema_path`` it was constructed with: it never caches a copy
    of the file, never holds open file handles, and never mutates
    :class:`AnnotationState` except as documented above. Multiple
    instances are safe to construct (e.g. one per GUI window) and
    can be reused for any number of save/reload calls.

    Parameters
    ----------
    schema_path:
        Optional path to ``semantic_map.schema.yaml``. Forwarded
        to :func:`validate_semantic_map_file`. If ``None``, the
        validator falls back to its built-in defaults, which match
        the schema shipped with ``museum_pointing_selector``.
    """

    def __init__(self, schema_path: Optional[Union[str, Path]] = None) -> None:
        self._schema_path: Optional[Path] = (
            Path(schema_path) if schema_path is not None else None
        )

    # ------------------------------------------------------------------
    # Public surface
    # ------------------------------------------------------------------

    def save(self, state: AnnotationState) -> SaveResult:
        """Validate the staged document and atomically write it to disk.

        The flow is:

          1. Re-read the on-disk file to recover the top-level
             YAML keys (``schema_version``, ``bounds``, ``map_source``,
             ...). The staged list is the only thing that should
             change; everything else is preserved.
          2. Replace the document's ``exhibits`` field with a deep
             copy of :attr:`AnnotationState.staged_exhibits`.
          3. Write the new document to a temp file in the same
             directory as the target (so ``os.replace`` is atomic
             on the same filesystem).
          4. Call :func:`validate_semantic_map_file` on the temp
             file. On any validator error, remove the temp file and
             return :class:`SaveResult` with ``success=False``;
             :class:`AnnotationState` is **not** touched.
          5. On validator success, ``os.replace`` the temp file
             onto the target path, then refresh
             ``original_file_mtime``, ``original_file_hash`` and
             ``current_exhibits`` on ``state`` so the dirty and
             conflict flags flip back to ``False``.

        Parameters
        ----------
        state:
            The GUI's staged annotation state. Must have a non-``None``
            :attr:`~AnnotationState.file_path`.

        Returns
        -------
        SaveResult
            ``success=True`` and ``file_written=True`` on a clean
            commit. ``success=False`` and ``file_written=False``
            (with ``errors`` populated) on any failure; the on-disk
            file is unchanged and ``state`` is byte-for-byte
            identical to its pre-call shape.
        """
        if state.file_path is None:
            return SaveResult(
                success=False,
                errors=[
                    "[error] no file is loaded into the staged state; "
                    "call AnnotationState.load_from_file before save()"
                ],
                file_written=False,
            )

        target = state.file_path
        if not isinstance(target, Path):
            # Defensive: load_from_file always sets a Path. Anything
            # else is a programming error in the caller.
            return SaveResult(
                success=False,
                errors=[
                    f"[error] state.file_path must be a pathlib.Path, "
                    f"got {type(target).__name__}"
                ],
                file_written=False,
            )

        # Step 1: read the current file to recover top-level structure.
        current_doc: Dict[str, Any]
        try:
            with target.open("r", encoding="utf-8") as fh:
                loaded = yaml.safe_load(fh)
        except FileNotFoundError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] current semantic map does not exist on "
                    f"disk: {target} ({exc})"
                ],
                file_written=False,
            )
        except PermissionError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] current semantic map is not readable: "
                    f"{target} ({exc})"
                ],
                file_written=False,
            )
        except yaml.YAMLError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] current semantic map is not valid YAML: "
                    f"{target} ({exc})"
                ],
                file_written=False,
            )
        except OSError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] failed to read current semantic map: "
                    f"{target} ({exc})"
                ],
                file_written=False,
            )

        if loaded is None:
            current_doc = {}
        elif isinstance(loaded, dict):
            current_doc = loaded
        else:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] current semantic map must be a YAML "
                    f"mapping at the top level, got "
                    f"{type(loaded).__name__}"
                ],
                file_written=False,
            )

        # Step 2: build the new doc with the staged exhibits.
        new_doc: Dict[str, Any] = dict(current_doc)
        new_doc["exhibits"] = copy.deepcopy(state.staged_exhibits)

        # Step 3: write to a temp file in the same directory.
        target.parent.mkdir(parents=True, exist_ok=True)
        try:
            fd, tmp_name = tempfile.mkstemp(
                prefix="_write_bridge_",
                suffix=".yaml",
                dir=str(target.parent),
            )
        except PermissionError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] no write permission for semantic-map directory: "
                    f"{target.parent} ({exc})"
                ],
                file_written=False,
            )
        except OSError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] failed to create temp file for atomic "
                    f"write in {target.parent} ({exc})"
                ],
                file_written=False,
            )

        tmp_path = Path(tmp_name)
        try:
            try:
                with os.fdopen(fd, "w", encoding="utf-8") as fh:
                    yaml.safe_dump(
                        new_doc,
                        fh,
                        allow_unicode=True,
                        sort_keys=False,
                        default_flow_style=False,
                        width=4096,
                    )
                    fh.flush()
                    os.fsync(fh.fileno())
            except OSError as exc:
                return SaveResult(
                    success=False,
                    errors=[
                        f"[error] failed to write temp file "
                        f"{tmp_path} ({exc})"
                    ],
                    file_written=False,
                )

            # Step 4: validate the temp file.
            try:
                validate_semantic_map_file(tmp_path, self._schema_path)
            except SemanticMapError as exc:
                # Validation failed -> clean up temp + return failure.
                # The staged state is intentionally left intact.
                _safe_unlink(tmp_path)
                errors = _split_error_message(str(exc))
                return SaveResult(
                    success=False,
                    errors=errors,
                    file_written=False,
                )
            except FileNotFoundError as exc:
                # The temp file disappeared between write and read.
                _safe_unlink(tmp_path)
                return SaveResult(
                    success=False,
                    errors=[
                        f"[error] temp file vanished before validation: "
                        f"{tmp_path} ({exc})"
                    ],
                    file_written=False,
                )
            except OSError as exc:
                _safe_unlink(tmp_path)
                return SaveResult(
                    success=False,
                    errors=[
                        f"[error] failed to read temp file for "
                        f"validation: {tmp_path} ({exc})"
                    ],
                    file_written=False,
                )

            # Step 5: atomic rename onto the target.
            try:
                os.replace(str(tmp_path), str(target))
            except OSError as exc:
                # Rename failed (cross-device link, permissions, ...).
                # Clean up the orphan temp file.
                _safe_unlink(tmp_path)
                return SaveResult(
                    success=False,
                    errors=[
                        f"[error] atomic rename failed: "
                        f"{tmp_path} -> {target} ({exc})"
                    ],
                    file_written=False,
                )
        except BaseException:
            # KeyboardInterrupt / SystemExit / unexpected exceptions:
            # the contract from museum_pointing_annotate._atomic_write_yaml
            # is to clean up the temp file so the workspace is never
            # left with a dangling ".tmp".
            _safe_unlink(tmp_path)
            raise

        # Step 6: refresh the on-disk snapshot on the staged state.
        # We do this last so that a failure here does not roll back
        # an already-successful write -- the file is on disk, the
        # state just disagrees with itself momentarily. The next
        # reload will reconcile.
        try:
            new_bytes = target.read_bytes()
            new_mtime = target.stat().st_mtime
            new_hash = hashlib.sha256(new_bytes).hexdigest()
        except OSError as exc:
            return SaveResult(
                success=False,
                errors=[
                    f"[error] file was written but could not be re-read "
                    f"to refresh state snapshot: {target} ({exc})"
                ],
                # We did write the file. The caller can decide whether
                # to treat this as a hard failure or a soft warning;
                # we report it as failure to be conservative.
                file_written=True,
            )

        state.original_file_mtime = new_mtime
        state.original_file_hash = new_hash
        state.current_exhibits = copy.deepcopy(state.staged_exhibits)

        return SaveResult(
            success=True,
            errors=[],
            file_written=True,
        )

    def reload(self, state: AnnotationState) -> ReloadResult:
        """Discard staged edits and re-read the on-disk file.

        This is the GUI's "I have unsaved edits but the file on disk
        was changed by someone else (or I want to start over)" button.
        Delegating to :meth:`AnnotationState.load_from_file` makes
        the "discard staged" semantics automatic: the load
        implementation deep-copies the freshly-parsed exhibits into
        both ``current_exhibits`` and ``staged_exhibits``, and
        refreshes the mtime / hash snapshot -- so any prior
        :meth:`AnnotationState.stage_create` /
        :meth:`AnnotationState.stage_update` /
        :meth:`AnnotationState.stage_delete` calls are
        intentionally wiped.

        Parameters
        ----------
        state:
            The GUI's staged annotation state. Must have a non-``None``
            :attr:`~AnnotationState.file_path`.

        Returns
        -------
        ReloadResult
            ``success=True`` and ``file_reloaded=True`` on a clean
            reload. ``success=False`` (with ``errors`` populated)
            on any failure; ``state`` is left untouched in that case.
        """
        if state.file_path is None:
            return ReloadResult(
                success=False,
                errors=[
                    "[error] no file is loaded into the staged state; "
                    "call AnnotationState.load_from_file before reload()"
                ],
                file_reloaded=False,
            )

        try:
            state.load_from_file(state.file_path)
        except FileNotFoundError as exc:
            return ReloadResult(
                success=False,
                errors=[
                    f"[error] semantic map disappeared from disk: "
                    f"{state.file_path} ({exc})"
                ],
                file_reloaded=False,
            )
        except (IsADirectoryError, PermissionError, OSError) as exc:
            return ReloadResult(
                success=False,
                errors=[
                    f"[error] failed to read semantic map for reload: "
                    f"{state.file_path} ({exc})"
                ],
                file_reloaded=False,
            )
        except yaml.YAMLError as exc:
            return ReloadResult(
                success=False,
                errors=[
                    f"[error] semantic map on disk is not valid YAML: "
                    f"{state.file_path} ({exc})"
                ],
                file_reloaded=False,
            )
        except ValueError as exc:
            return ReloadResult(
                success=False,
                errors=[
                    f"[error] semantic map on disk has an invalid shape: "
                    f"{state.file_path} ({exc})"
                ],
                file_reloaded=False,
            )

        return ReloadResult(
            success=True,
            errors=[],
            file_reloaded=True,
        )


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


def _safe_unlink(path: Path) -> None:
    """Best-effort unlink that swallows ``OSError``.

    Mirrors the cleanup contract from
    ``scripts.museum_pointing_annotate._atomic_write_yaml``: a leftover
    temp file is not worth crashing over, but we still want the
    common case to actually remove the file.
    """
    try:
        path.unlink()
    except OSError:
        pass


def _split_error_message(message: str) -> List[str]:
    """Turn a :class:`SemanticMapError` message into a list of lines.

    The validator joins its per-rule failures with ``"\\n"`` and
    prefixes every rule with ``"[error] "``. We split on newlines
    and drop empty lines so the GUI can render each error as its
    own row in a status / dialog widget.
    """
    return [line for line in str(message).splitlines() if line.strip()]


__all__ = [
    "ReloadResult",
    "SaveResult",
    "WriteBridge",
]
