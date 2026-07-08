"""In-memory staged annotation state for the museum pointing selector GUI.

This module defines :class:`AnnotationState`, the single source of
truth for what the GUI has loaded, what the operator has staged, and
whether the on-disk file has been touched by someone else in the
meantime.

Design contract
---------------

* **Staging only.** :meth:`stage_create`, :meth:`stage_update`, and
  :meth:`stage_delete` mutate :attr:`AnnotationState.staged_exhibits`
  in memory; they never open or write to a file. Persisting the staged
  state to disk is a separate concern owned by another task.
* **Load snapshot.** :meth:`load_from_file` records the file's mtime
  and SHA-256 content hash. Those two values together are the
  "identity" used by :meth:`has_conflict` to detect that the file was
  changed externally between load and save.
* **No validator coupling.** This module intentionally does not call
  the package validator. It parses YAML defensively and treats each
  ``exhibits`` entry as an opaque dict. Validation is a separate
  concern (Task 8).
* **No ROS dependency.** The module imports nothing from ``rclpy`` or
  any ROS runtime; it depends only on the standard library and
  PyYAML.

Comparison notes
----------------

The "is dirty" predicate compares the staged list against the
snapshot taken at load time. The two lists always contain distinct
``dict`` instances, but ``dict.__eq__`` is value-based, so
``staged != current`` correctly detects structural changes
(including nested ones such as ``pose`` / ``region`` / ``aliases``)
without leaking aliasing artefacts.
"""

from __future__ import annotations

import copy
import hashlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

import yaml


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------


def _coerce_exhibits(doc: Any, source: Path) -> List[Dict[str, Any]]:
    """Return the ``exhibits`` list from a freshly parsed YAML document.

    Permissive on purpose: this module is not the validator (Task 8).
    It only enforces the minimal shape needed to be a useful in-memory
    model -- top-level mapping, ``exhibits`` is a list, each entry is
    a mapping. Anything richer (required keys, frame whitelist, bounds
    check, NaN guard, ... ) belongs to the validator and is *not*
    re-implemented here.
    """
    if not isinstance(doc, dict):
        raise ValueError(
            f"semantic map {source} must be a YAML mapping at the top "
            f"level, got {type(doc).__name__}"
        )
    raw = doc.get("exhibits")
    if raw is None:
        return []
    if not isinstance(raw, list):
        raise ValueError(
            f"semantic map {source} 'exhibits' must be a list, got "
            f"{type(raw).__name__}"
        )
    out: List[Dict[str, Any]] = []
    for idx, entry in enumerate(raw):
        if not isinstance(entry, dict):
            raise ValueError(
                f"semantic map {source} exhibits[{idx}] must be a "
                f"mapping, got {type(entry).__name__}"
            )
        out.append(entry)
    return out


# ---------------------------------------------------------------------------
# State model
# ---------------------------------------------------------------------------


@dataclass
class AnnotationState:
    """Staged annotation state for the GUI.

    Attributes
    ----------
    file_path:
        Absolute path to the loaded semantic-map file, or ``None`` if
        :meth:`load_from_file` has not been called (or has been called
        on a file that no longer exists).
    original_file_mtime:
        Filesystem mtime captured at load time, in seconds since the
        epoch. ``None`` until :meth:`load_from_file` is called.
    original_file_hash:
        Lower-case hex SHA-256 of the file's bytes captured at load
        time. ``None`` until :meth:`load_from_file` is called.
    current_exhibits:
        Deep-copied list of exhibit dicts as they appeared on disk at
        load time. Treated as the immutable "original" snapshot used
        by :meth:`is_dirty` and :meth:`has_conflict`.
    staged_exhibits:
        Working list of exhibit dicts. ``stage_*`` methods mutate this
        list in place. Initially a deep copy of ``current_exhibits``;
        the two lists are *not* aliases.
    selected_exhibit_id:
        Id of the exhibit currently selected in the GUI, or ``None``
        when nothing is selected.
    selected_annotation_index:
        Index within the selected exhibit's annotation list, or
        ``None`` when no annotation is selected.
    """

    file_path: Optional[Path] = None
    original_file_mtime: Optional[float] = None
    original_file_hash: Optional[str] = None
    current_exhibits: List[Dict[str, Any]] = field(default_factory=list)
    staged_exhibits: List[Dict[str, Any]] = field(default_factory=list)
    selected_exhibit_id: Optional[str] = None
    selected_annotation_index: Optional[int] = None

    # ------------------------------------------------------------------
    # Loading
    # ------------------------------------------------------------------

    def load_from_file(self, path: Union[str, Path]) -> None:
        """Load ``path`` and snapshot its mtime and content hash.

        The exhibits list is parsed with :func:`yaml.safe_load` and
        copied twice: once into :attr:`current_exhibits` (the immutable
        "original" snapshot used by :meth:`is_dirty` and
        :meth:`has_conflict`) and once into :attr:`staged_exhibits`
        (the working list the ``stage_*`` methods mutate).

        Calling this method on an already-loaded state replaces the
        existing snapshot and discards any unsaved staged changes.
        Selection state is reset to ``None``.

        Parameters
        ----------
        path:
            Path to a YAML semantic-map file. The file must exist and
            be a regular file.

        Raises
        ------
        FileNotFoundError
            ``path`` does not exist.
        IsADirectoryError
            ``path`` is a directory (or other non-regular file).
        PermissionError
            ``path`` is not readable.
        ValueError
            The YAML does not contain a top-level mapping with an
            ``exhibits`` list of mappings.
        yaml.YAMLError
            ``path`` is not valid YAML.
        """
        p = Path(path)
        if not p.exists():
            raise FileNotFoundError(
                f"semantic map file does not exist: {p}"
            )
        if not p.is_file():
            raise IsADirectoryError(
                f"semantic map path is not a regular file: {p}"
            )

        raw_bytes = p.read_bytes()
        mtime = p.stat().st_mtime
        digest = hashlib.sha256(raw_bytes).hexdigest()

        doc = yaml.safe_load(raw_bytes)
        exhibits = _coerce_exhibits(doc, p)

        self.file_path = p
        self.original_file_mtime = mtime
        self.original_file_hash = digest
        # Two independent deep copies so later mutations to
        # ``staged_exhibits`` cannot leak back into ``current_exhibits``
        # and so equality checks in ``is_dirty`` do not see aliases.
        self.current_exhibits = copy.deepcopy(exhibits)
        self.staged_exhibits = copy.deepcopy(exhibits)
        # Reset selection on load; the GUI can re-establish it.
        self.selected_exhibit_id = None
        self.selected_annotation_index = None

    # ------------------------------------------------------------------
    # Staging
    # ------------------------------------------------------------------

    def _index_of(self, exhibit_id: str) -> int:
        """Return the index of ``exhibit_id`` in ``staged_exhibits``.

        Raises
        ------
        KeyError
            ``exhibit_id`` is not present in the staged list.
        """
        for idx, entry in enumerate(self.staged_exhibits):
            if entry.get("id") == exhibit_id:
                return idx
        raise KeyError(
            f"exhibit id {exhibit_id!r} is not in the staged list"
        )

    def stage_create(self, entry: Dict[str, Any]) -> None:
        """Stage a brand-new exhibit entry.

        Appends a deep copy of ``entry`` to :attr:`staged_exhibits`.
        Use :meth:`stage_update` to modify an entry that already exists
        in the staged list -- the GUI should never silently overwrite
        an existing id during a "create" operation.

        Parameters
        ----------
        entry:
            Mapping describing the new exhibit. Must contain a
            non-empty ``id`` field. The dict is deep-copied before
            being stored so later caller mutations cannot corrupt the
            staged state.

        Raises
        ------
        ValueError
            ``entry`` is not a dict, has no non-empty string ``id``,
            or an entry with the same id is already staged.
        """
        if not isinstance(entry, dict):
            raise ValueError(
                f"stage_create entry must be a dict, got "
                f"{type(entry).__name__}"
            )
        exhibit_id = entry.get("id")
        if not isinstance(exhibit_id, str) or not exhibit_id:
            raise ValueError(
                "stage_create entry must include a non-empty 'id' "
                "field"
            )
        try:
            self._index_of(exhibit_id)
        except KeyError:
            pass
        else:
            raise ValueError(
                f"exhibit id {exhibit_id!r} is already staged; use "
                "stage_update to modify an existing entry"
            )
        self.staged_exhibits.append(copy.deepcopy(entry))

    def stage_update(self, exhibit_id: str, entry: Dict[str, Any]) -> None:
        """Stage a replacement of the entry with id ``exhibit_id``.

        The entry at the matching index in :attr:`staged_exhibits` is
        replaced with a deep copy of ``entry``. The replacement must
        carry the same ``id`` (changing the id of an existing entry
        would be ambiguous: the caller should delete the old entry and
        create a new one instead).

        Parameters
        ----------
        exhibit_id:
            Id of the exhibit entry to replace. Must already exist in
            :attr:`staged_exhibits` and must be a non-empty string.
        entry:
            Replacement entry mapping. The ``id`` field, if present,
            must equal ``exhibit_id``.

        Raises
        ------
        ValueError
            ``exhibit_id`` is not a non-empty string, ``entry`` is
            not a dict, or ``entry['id']`` does not match
            ``exhibit_id``.
        KeyError
            ``exhibit_id`` is not in the staged list.
        """
        if not isinstance(exhibit_id, str) or not exhibit_id:
            raise ValueError(
                "stage_update exhibit_id must be a non-empty string"
            )
        if not isinstance(entry, dict):
            raise ValueError(
                f"stage_update entry must be a dict, got "
                f"{type(entry).__name__}"
            )
        new_id = entry.get("id", exhibit_id)
        if new_id != exhibit_id:
            raise ValueError(
                f"stage_update cannot change exhibit id: "
                f"{exhibit_id!r} -> {new_id!r}"
            )
        idx = self._index_of(exhibit_id)
        self.staged_exhibits[idx] = copy.deepcopy(entry)

    def stage_delete(self, exhibit_id: str) -> None:
        """Stage deletion of the entry with id ``exhibit_id``.

        If the deleted entry was selected, both selection fields are
        cleared so the GUI does not end up pointing at a row that no
        longer exists.

        Parameters
        ----------
        exhibit_id:
            Id of the exhibit entry to remove. Must already exist in
            :attr:`staged_exhibits`.

        Raises
        ------
        ValueError
            ``exhibit_id`` is not a non-empty string.
        KeyError
            ``exhibit_id`` is not in the staged list.
        """
        if not isinstance(exhibit_id, str) or not exhibit_id:
            raise ValueError(
                "stage_delete exhibit_id must be a non-empty string"
            )
        idx = self._index_of(exhibit_id)
        del self.staged_exhibits[idx]
        if self.selected_exhibit_id == exhibit_id:
            self.selected_exhibit_id = None
            self.selected_annotation_index = None

    # ------------------------------------------------------------------
    # Inspection
    # ------------------------------------------------------------------

    def get_staged(self) -> List[Dict[str, Any]]:
        """Return a deep copy of the staged exhibits list.

        The returned list (and the dicts inside it) is independent of
        :attr:`staged_exhibits`: callers can mutate it freely without
        affecting the model's working state.
        """
        return copy.deepcopy(self.staged_exhibits)

    def is_dirty(self) -> bool:
        """Return ``True`` iff the staged list diverges from the snapshot.

        A staged model is dirty when at least one exhibit has been
        created, updated, deleted, or reordered relative to the list
        captured at :meth:`load_from_file` time. The comparison walks
        both lists pairwise; dict equality in Python is value-based
        and therefore catches nested changes (pose / region / aliases
        / metadata) correctly.
        """
        if len(self.staged_exhibits) != len(self.current_exhibits):
            return True
        for staged, current in zip(
            self.staged_exhibits, self.current_exhibits
        ):
            if staged != current:
                return True
        return False

    # ------------------------------------------------------------------
    # Conflict detection
    # ------------------------------------------------------------------

    def _check_disk(self) -> Optional[str]:
        """Return a human-readable conflict reason, or ``None``.

        Re-stats the loaded file and compares its mtime and SHA-256
        content hash against the snapshot captured at
        :meth:`load_from_file` time. Both values must match for the
        state to be conflict-free; either one diverging is enough to
        flag the file as externally modified.

        Returns
        -------
        str or None
            ``None`` when no file has been loaded (nothing to
            conflict with) or when the file's identity matches the
            snapshot. Otherwise a short human-readable explanation
            suitable for surfacing in a GUI status bar.
        """
        if self.file_path is None:
            return None
        p = self.file_path
        if not p.exists():
            return "file missing on disk"
        try:
            current_mtime = p.stat().st_mtime
        except OSError as exc:
            return f"file unreadable: {exc}"
        mtime_matches = (
            self.original_file_mtime is not None
            and current_mtime == self.original_file_mtime
        )
        if mtime_matches:
            return None
        # Mtime diverged -- distinguish "content also changed" from
        # "mtime only" (e.g. a touch or a metadata-preserving copy).
        try:
            current_hash = hashlib.sha256(p.read_bytes()).hexdigest()
        except OSError as exc:
            return f"file unreadable: {exc}"
        hash_matches = (
            self.original_file_hash is not None
            and current_hash == self.original_file_hash
        )
        if not hash_matches:
            return (
                "file mtime and content changed on disk "
                f"(mtime {self.original_file_mtime} -> "
                f"{current_mtime}; sha256 "
                f"{self.original_file_hash} -> {current_hash})"
            )
        return (
            "file mtime changed on disk "
            f"(mtime {self.original_file_mtime} -> "
            f"{current_mtime}); content hash matches"
        )

    def has_conflict(self) -> bool:
        """Return ``True`` iff the on-disk file has changed since load.

        The check is a re-stat of the file's mtime and SHA-256 against
        the values captured by :meth:`load_from_file`. Either one
        diverging is enough to flag a conflict. Returns ``False`` when
        no file has been loaded yet.
        """
        return self._check_disk() is not None

    def get_conflict_reason(self) -> str:
        """Return a human-readable explanation of the current conflict.

        Returns the empty string when there is no conflict (including
        the case where no file has been loaded).
        """
        reason = self._check_disk()
        return reason if reason is not None else ""


__all__ = ["AnnotationState"]
