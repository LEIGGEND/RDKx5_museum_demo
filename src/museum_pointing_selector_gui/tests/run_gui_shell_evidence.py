"""Headless smoke test for the AnnotationApp wiring (Task 11).

Exercises the five flows called out in the Task 11 deliverable against
a real :class:`~museum_pointing_selector_gui.gui_shell.AnnotationApp`
under ``xvfb-run``:

  1. save happy    -- state dirty -> save -> state clean, sidebar Clean
  2. save invalid  -- validator rejects, sidebar shows error, file untouched
  3. save conflict -- on-disk file changed, warning dialog shown, save proceeds
  4. close dirty   -- three-way prompt, cancel keeps the window open
  5. reload        -- dirty -> confirm -> reload succeeds, state clean

The script uses an in-memory :class:`Dialogs` mock so no real modal
dialog ever opens. Run from the workspace root::

    cd /root/robot_ws
    source envs.sh
    xvfb-run python3 src/museum_pointing_selector_gui/tests/run_gui_shell_evidence.py
"""

from __future__ import annotations

import copy
import hashlib
import os
import shutil
import sys
import tempfile
import tkinter as tk
from pathlib import Path
from typing import Any, List, Optional, Tuple


# Allow running this file directly without installing the package.
_HERE = Path(__file__).resolve()
_SRC_PKG = _HERE.parents[1]  # /root/robot_ws/src/museum_pointing_selector_gui
_INSTALL_PKG = Path(
    "/root/robot_ws/install/museum_pointing_selector_gui/lib/python3.10/site-packages"
)
for candidate in (_SRC_PKG, _INSTALL_PKG):
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from museum_pointing_selector_gui.gui_shell import AnnotationApp, Dialogs
from museum_pointing_selector_gui.sidebar import (
    DIRTY_CLEAN_TEXT,
    DIRTY_DIRTY_TEXT,
    ERROR_NONE_TEXT,
)
from museum_pointing_selector_gui.staged_state import AnnotationState
from museum_pointing_selector_gui.write_bridge import WriteBridge


SCHEMA_PATH = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/"
    "semantic_map.schema.yaml"
)
FIXTURE = _HERE.parent / "fixtures" / "valid_semantic_map.yaml"


# ---------------------------------------------------------------------------
# Mock dialogs
# ---------------------------------------------------------------------------


class MockDialogs(Dialogs):
    """Dialogs that record calls and return scripted answers.

    ``answers`` is consumed left-to-right on each call to
    ``askyesno`` / ``askyesnocancel``. The test sets the answers
    it expects the operator to give, then drives the app and
    asserts that every answer was consumed and that the recorded
    calls match the expected titles.
    """

    def __init__(self, answers: Optional[List[Optional[bool]]] = None) -> None:
        self._answers: List[Optional[bool]] = list(answers or [])
        self.calls: List[Tuple[str, str, str]] = []
        self.error_calls: List[Tuple[str, str]] = []
        self.warning_calls: List[Tuple[str, str]] = []

    def askyesno(self, title: str, message: str) -> bool:
        self.calls.append(("askyesno", title, message))
        if not self._answers:
            raise RuntimeError(
                f"MockDialogs.askyesno called with no scripted answer: {title!r}"
            )
        ans = self._answers.pop(0)
        if ans is None:
            raise RuntimeError(
                f"MockDialogs.askyesno got a None answer (use askyesnocancel): {title!r}"
            )
        return bool(ans)

    def askyesnocancel(self, title: str, message: str) -> Optional[bool]:
        self.calls.append(("askyesnocancel", title, message))
        if not self._answers:
            raise RuntimeError(
                f"MockDialogs.askyesnocancel called with no scripted answer: {title!r}"
            )
        ans = self._answers.pop(0)
        return ans

    def showerror(self, title: str, message: str) -> None:
        self.error_calls.append((title, message))

    def showwarning(self, title: str, message: str) -> None:
        self.warning_calls.append((title, message))


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


class Scenario:
    """Bundle a temp file, state, bridge, and app for one scenario."""

    def __init__(self, valid_yaml: Path, schema_path: Path) -> None:
        self.tmpdir = Path(tempfile.mkdtemp(prefix="gui_shell_evidence_"))
        self.target = self.tmpdir / "semantic_map.yaml"
        shutil.copy2(valid_yaml, self.target)
        self.schema_path = schema_path
        self.state = AnnotationState()
        self.state.load_from_file(self.target)
        self.bridge = WriteBridge(schema_path=schema_path)
        self.dialogs: MockDialogs = MockDialogs()
        self.app: Optional[AnnotationApp] = None

    def build_app(self, *, owns_root: bool = True) -> AnnotationApp:
        """Construct the AnnotationApp with the scenario's state / bridge.

        ``owns_root=True`` (the default) lets the app destroy the
        root on close, which is what the close-flow tests want to
        observe. ``owns_root=False`` is used by tests that want to
        keep the root alive across multiple scenarios.
        """
        if owns_root:
            self.app = AnnotationApp(
                state=self.state,
                bridge=self.bridge,
                dialogs=self.dialogs,
            )
        else:
            root = tk.Tk()
            self.app = AnnotationApp(
                root=root,
                state=self.state,
                bridge=self.bridge,
                dialogs=self.dialogs,
            )
        return self.app

    def cleanup(self) -> None:
        if self.app is not None:
            self.app.destroy()
        shutil.rmtree(self.tmpdir, ignore_errors=True)


def _check(label: str, condition: bool, detail: str = "") -> bool:
    if condition:
        print(f"  OK   {label}" + (f" -- {detail}" if detail else ""))
        return True
    print(f"  FAIL {label}" + (f" -- {detail}" if detail else ""))
    return False


def _dirty_label_value(app: AnnotationApp) -> str:
    return str(app.sidebar._dirty_text.get())


def _error_label_value(app: AnnotationApp) -> str:
    return str(app.sidebar._error_text.get())


def _touch_external_edit(path: Path) -> None:
    """Re-write the on-disk file with a one-byte change to trigger
    ``has_conflict()`` without breaking validation."""
    text = path.read_text(encoding="utf-8")
    if "  - id: exhibit_alpha" in text:
        new_text = text.replace(
            "Alpha exhibit", "Alpha exhibit (externally edited)", 1
        )
    else:
        # Fallback: append a comment-ish metadata tweak.
        new_text = text + "\n# touched by evidence test\n"
    path.write_text(new_text, encoding="utf-8")
    # Make sure mtime is later than the original snapshot.
    import time

    time.sleep(0.05)
    new_mtime = path.stat().st_mtime
    os.utime(path, (new_mtime, new_mtime))


# ---------------------------------------------------------------------------
# Scenarios
# ---------------------------------------------------------------------------


def scenario_save_happy() -> int:
    print("\n=== Scenario 1: save happy path ===")
    s = Scenario(FIXTURE, SCHEMA_PATH)
    s.build_app()
    failures: List[str] = []
    try:
        s.state.stage_update(
            "exhibit_alpha",
            {
                "id": "exhibit_alpha",
                "frame": "map",
                "label": "Alpha exhibit (saved)",
                "pose": {"x": 0.25, "y": -0.25, "yaw": 0.1},
                "aliases": ["exhibit_alpha", "alpha"],
            },
        )
        s.app._refresh_sidebar()
        if not _check("state.dirty after stage_update", s.state.is_dirty()):
            failures.append("dirty-pre")
        if not _check(
            "sidebar.dirty_label = Unsaved changes",
            _dirty_label_value(s.app) == DIRTY_DIRTY_TEXT,
        ):
            failures.append("dirty-label-pre")
        if not _check(
            "sidebar.error_label empty",
            _error_label_value(s.app) == ERROR_NONE_TEXT,
        ):
            failures.append("error-label-pre")

        ok = s.app._on_save()
        if not _check("_on_save returns True", ok):
            failures.append("save-return")
        if not _check("state clean after save", not s.state.is_dirty()):
            failures.append("dirty-post")
        if not _check(
            "sidebar.dirty_label = Clean",
            _dirty_label_value(s.app) == DIRTY_CLEAN_TEXT,
        ):
            failures.append("dirty-label-post")
        if not _check(
            "sidebar.error_label still empty",
            _error_label_value(s.app) == ERROR_NONE_TEXT,
        ):
            failures.append("error-label-post")
        if not _check(
            "no error / warning dialogs shown",
            not s.dialogs.error_calls and not s.dialogs.warning_calls,
        ):
            failures.append("dialogs")
    finally:
        s.cleanup()
    if failures:
        print(f"  -> {len(failures)} failure(s): {failures}")
        return 1
    print("  -> save happy: PASS")
    return 0


def scenario_save_invalid() -> int:
    print("\n=== Scenario 2: save invalid path ===")
    s = Scenario(FIXTURE, SCHEMA_PATH)
    s.build_app()
    failures: List[str] = []
    try:
        pre_bytes = s.target.read_bytes()
        pre_hash = hashlib.sha256(pre_bytes).hexdigest()

        # Stage an entry the validator will reject wholesale:
        # bad id pattern, bad frame, out-of-bounds pose.
        s.state.stage_create(
            {
                "id": "NOT-LOWER-CASE",
                "frame": "not_in_allowed_frames",
                "label": "deliberately invalid",
                "pose": {"x": 999.0, "y": 999.0},
            }
        )
        s.app._refresh_sidebar()
        if not _check("state.dirty after stage_create", s.state.is_dirty()):
            failures.append("dirty-pre")
        if not _check(
            "sidebar.dirty_label = Unsaved changes",
            _dirty_label_value(s.app) == DIRTY_DIRTY_TEXT,
        ):
            failures.append("dirty-label")

        ok = s.app._on_save()
        if not _check("_on_save returns False", not ok):
            failures.append("save-return")
        if not _check("state still dirty", s.state.is_dirty()):
            failures.append("dirty-post")
        if not _check(
            "sidebar.dirty_label = Unsaved changes",
            _dirty_label_value(s.app) == DIRTY_DIRTY_TEXT,
        ):
            failures.append("dirty-label-post")
        err_text = _error_label_value(s.app)
        if not _check("sidebar.error_label populated", len(err_text) > 0):
            failures.append("error-label")
        if not _check(
            "error label mentions the bad id",
            "NOT-LOWER-CASE" in err_text,
            detail=err_text[:80],
        ):
            failures.append("error-label-content")
        if not _check(
            "showerror dialog called with Save failed",
            any(t == "Save failed" for t, _ in s.dialogs.error_calls),
        ):
            failures.append("showerror")

        post_bytes = s.target.read_bytes()
        if not _check(
            "on-disk file byte-for-byte unchanged",
            post_bytes == pre_bytes,
        ):
            failures.append("file-unchanged")
        if not _check(
            "on-disk file hash unchanged",
            hashlib.sha256(post_bytes).hexdigest() == pre_hash,
        ):
            failures.append("file-hash")
    finally:
        s.cleanup()
    if failures:
        print(f"  -> {len(failures)} failure(s): {failures}")
        return 1
    print("  -> save invalid: PASS")
    return 0


def scenario_save_conflict() -> int:
    print("\n=== Scenario 3: save conflict warning ===")
    s = Scenario(FIXTURE, SCHEMA_PATH)
    s.build_app()
    failures: List[str] = []
    try:
        # Stage a valid edit, then touch the on-disk file so the
        # bridge detects a conflict.
        s.state.stage_update(
            "exhibit_alpha",
            {
                "id": "exhibit_alpha",
                "frame": "map",
                "label": "Alpha exhibit (saved over conflict)",
                "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                "aliases": ["exhibit_alpha"],
            },
        )
        s.app._refresh_sidebar()
        _touch_external_edit(s.target)
        if not _check("has_conflict after external edit", s.state.has_conflict()):
            failures.append("has_conflict")

        # --- Sub-case 3a: operator clicks No -> save aborted ---
        s.dialogs = MockDialogs(answers=[False])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        ok = s.app._on_save()
        if not _check("askyesno called with External change detected",
                      any(t[0] == "askyesno" and t[1] == "External change detected"
                          for t in s.dialogs.calls)):
            failures.append("askyesno-title")
        if not _check("_on_save returns False (operator declined)", not ok):
            failures.append("save-declined")
        if not _check(
            "state still dirty (save was aborted)",
            s.state.is_dirty(),
        ):
            failures.append("still-dirty")

        # --- Sub-case 3b: operator clicks Yes -> save proceeds ---
        s.dialogs = MockDialogs(answers=[True])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        ok = s.app._on_save()
        if not _check("askyesno called (Yes branch)",
                      any(t[0] == "askyesno" and t[1] == "External change detected"
                          for t in s.dialogs.calls)):
            failures.append("askyesno-yes")
        if not _check("_on_save returns True (operator accepted)", ok):
            failures.append("save-accepted")
        if not _check("state clean after save-over-conflict",
                      not s.state.is_dirty()):
            failures.append("clean-post")
        if not _check(
            "sidebar.dirty_label = Clean",
            _dirty_label_value(s.app) == DIRTY_CLEAN_TEXT,
        ):
            failures.append("dirty-label")
    finally:
        s.cleanup()
    if failures:
        print(f"  -> {len(failures)} failure(s): {failures}")
        return 1
    print("  -> save conflict: PASS")
    return 0


def scenario_close_dirty() -> int:
    print("\n=== Scenario 4: close with dirty state ===")
    s = Scenario(FIXTURE, SCHEMA_PATH)
    s.build_app()
    failures: List[str] = []
    try:
        s.state.stage_update(
            "exhibit_alpha",
            {
                "id": "exhibit_alpha",
                "frame": "map",
                "label": "Alpha exhibit (will be saved on close)",
                "pose": {"x": 0.5, "y": 0.5, "yaw": 0.0},
                "aliases": ["exhibit_alpha"],
            },
        )
        s.app._refresh_sidebar()
        if not _check("state.dirty", s.state.is_dirty()):
            failures.append("dirty-pre")

        # --- Sub-case 4a: operator clicks Cancel -> window stays open ---
        s.dialogs = MockDialogs(answers=[None])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        s.app._on_close()
        if not _check(
            "askyesnocancel called with Discard unsaved changes?",
            any(
                t[0] == "askyesnocancel"
                and t[1] == "Discard unsaved changes?"
                for t in s.dialogs.calls
            ),
        ):
            failures.append("askyesnocancel-title")
        try:
            alive = bool(s.app.root.winfo_exists())
        except tk.TclError:
            alive = False
        if not _check("window NOT destroyed on cancel", alive):
            failures.append("cancel-alive")
        if not _check("state still dirty (cancel did not save)",
                      s.state.is_dirty()):
            failures.append("still-dirty-cancel")

        # --- Sub-case 4b: operator clicks No (save) -> save and close ---
        s.dialogs = MockDialogs(answers=[False])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        s.app._on_close()
        if not _check("state clean after save-on-close", not s.state.is_dirty()):
            failures.append("save-close-clean")
        try:
            alive = bool(s.app.root.winfo_exists())
        except tk.TclError:
            alive = False
        if not _check("window destroyed after save-on-close", not alive):
            failures.append("save-close-destroyed")

        # --- Sub-case 4c: operator clicks Yes (discard) -> close, no save ---
        # Re-stage dirty, fresh root, Yes answer.
        s.cleanup()
        s = Scenario(FIXTURE, SCHEMA_PATH)
        s.build_app()
        s.state.stage_update(
            "exhibit_alpha",
            {
                "id": "exhibit_alpha",
                "frame": "map",
                "label": "Alpha exhibit (will be discarded)",
                "pose": {"x": -0.5, "y": -0.5, "yaw": 0.0},
                "aliases": ["exhibit_alpha"],
            },
        )
        s.app._refresh_sidebar()
        s.dialogs = MockDialogs(answers=[True])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        s.app._on_close()
        try:
            alive = bool(s.app.root.winfo_exists())
        except tk.TclError:
            alive = False
        if not _check("window destroyed on Yes (discard)", not alive):
            failures.append("yes-destroyed")
    finally:
        s.cleanup()
    if failures:
        print(f"  -> {len(failures)} failure(s): {failures}")
        return 1
    print("  -> close dirty: PASS")
    return 0


def scenario_reload_confirmed() -> int:
    print("\n=== Scenario 5: reload with confirmation ===")
    s = Scenario(FIXTURE, SCHEMA_PATH)
    s.build_app()
    failures: List[str] = []
    try:
        pre_staged = copy.deepcopy(s.state.staged_exhibits)
        s.state.stage_update(
            "exhibit_alpha",
            {
                "id": "exhibit_alpha",
                "frame": "map",
                "label": "Alpha exhibit (will be discarded on reload)",
                "pose": {"x": 7.0, "y": 7.0, "yaw": 0.0},
                "aliases": ["exhibit_alpha"],
            },
        )
        s.state.stage_create(
            {
                "id": "exhibit_should_not_survive",
                "frame": "map",
                "label": "ephemeral",
                "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                "aliases": ["exhibit_should_not_survive"],
            }
        )
        s.app._refresh_sidebar()
        if not _check("state.dirty before reload", s.state.is_dirty()):
            failures.append("dirty-pre")

        # --- Sub-case 5a: operator clicks No -> reload aborted ---
        s.dialogs = MockDialogs(answers=[False])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        ok = s.app._on_reload()
        if not _check(
            "askyesno called with Discard staged edits?",
            any(
                t[0] == "askyesno" and t[1] == "Discard staged edits?"
                for t in s.dialogs.calls
            ),
        ):
            failures.append("askyesno-title")
        if not _check("_on_reload returns False (operator declined)", not ok):
            failures.append("reload-declined")
        if not _check("state still dirty (reload aborted)", s.state.is_dirty()):
            failures.append("still-dirty-no")

        # --- Sub-case 5b: operator clicks Yes -> reload proceeds ---
        s.dialogs = MockDialogs(answers=[True])
        s.app.dialogs = s.dialogs  # type: ignore[attr-defined]
        ok = s.app._on_reload()
        if not _check("_on_reload returns True (operator accepted)", ok):
            failures.append("reload-accepted")
        if not _check("state clean after reload", not s.state.is_dirty()):
            failures.append("clean-post")
        if not _check(
            "sidebar.dirty_label = Clean",
            _dirty_label_value(s.app) == DIRTY_CLEAN_TEXT,
        ):
            failures.append("dirty-label")
        reloaded_ids = [e["id"] for e in s.state.staged_exhibits]
        if not _check(
            "staged list restored to pre-edit content",
            reloaded_ids == [e["id"] for e in pre_staged],
        ):
            failures.append("staged-restored")
    finally:
        s.cleanup()
    if failures:
        print(f"  -> {len(failures)} failure(s): {failures}")
        return 1
    print("  -> reload confirmed: PASS")
    return 0


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


def main() -> int:
    if not FIXTURE.is_file():
        print(f"FIXTURE not found: {FIXTURE}", file=sys.stderr)
        return 1
    if not SCHEMA_PATH.is_file():
        print(f"SCHEMA not found: {SCHEMA_PATH}", file=sys.stderr)
        return 1

    results: List[Tuple[str, int]] = []
    for name, fn in (
        ("save-happy", scenario_save_happy),
        ("save-invalid", scenario_save_invalid),
        ("save-conflict", scenario_save_conflict),
        ("close-dirty", scenario_close_dirty),
        ("reload-confirmed", scenario_reload_confirmed),
    ):
        rc = fn()
        results.append((name, rc))

    print("\n=== Summary ===")
    for name, rc in results:
        status = "PASS" if rc == 0 else "FAIL"
        print(f"  {name:20s} {status}")
    return 0 if all(rc == 0 for _, rc in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
