"""Pytest bootstrap for the museum_pointing_selector_gui tests.

Makes the ``museum_pointing_selector_gui`` and
``museum_pointing_selector`` packages importable when pytest is invoked
directly from a checkout without the colcon install overlay. The two
packages live in ``.../src/<pkg>/<pkg>/``; the isolated-install layout
puts the installable copies under ``install/.../site-packages/``. This
file mirrors the bootstrap used by the existing per-module test files
and by ``museum_pointing_selector/test/conftest.py``.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_SRC_GUI = _HERE.parent
_SEL_PARENT = _HERE.parent.parent / "museum_pointing_selector"
_INSTALL_GUI = Path(
    "/root/robot_ws/install/museum_pointing_selector_gui/lib/"
    "python3.10/site-packages"
)
_INSTALL_SEL = Path(
    "/root/robot_ws/install/museum_pointing_selector/lib/"
    "python3.10/site-packages"
)

for candidate in (_INSTALL_GUI, _INSTALL_SEL, _SRC_GUI, _SEL_PARENT):
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))


PGM_PATH: Path = Path(
    "/root/robot_ws/src/originbot_navigation/maps/museum_map_v2.pgm"
)
SEMANTIC_MAP_SCHEMA: Path = Path(
    "/root/robot_ws/src/museum_pointing_selector/config/"
    "semantic_map.schema.yaml"
)
VALID_SEMANTIC_MAP_FIXTURE: Path = (
    _HERE / "fixtures" / "valid_semantic_map.yaml"
)


def _assert_pgm_exists() -> None:
    """The real PGM is required by the canvas / tools.

    Surfacing a clear error at session start is more useful than
    letting every individual test fail with the same ``FileNotFoundError``.
    """
    if not PGM_PATH.is_file():
        raise FileNotFoundError(
            f"Task 13 GUI tests require the real museum map PGM at "
            f"{PGM_PATH}; the file is missing"
        )


_assert_pgm_exists()
