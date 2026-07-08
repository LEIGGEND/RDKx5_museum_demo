"""Staged annotation state model for the museum pointing selector GUI.

The :class:`AnnotationState` defined in :mod:`.model` is a pure-Python
in-memory state container used by the GUI to track:

* the loaded semantic-map file (path, mtime, content-hash snapshot),
* the original exhibit list as it appeared on disk at load time,
* the staged exhibit list with create/update/delete operations applied,
* the currently selected exhibit id and annotation index,
* dirty and conflict flags derived from those snapshots.

This subpackage never writes to disk. Persisting the staged state is
the responsibility of a separate component.
"""

from .model import AnnotationState

__all__ = ["AnnotationState"]
