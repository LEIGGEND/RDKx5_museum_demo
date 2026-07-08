"""Pytest bootstrap for the museum_pointing_selector tests.

Makes the ``museum_pointing_selector`` package importable without
requiring a colcon install. The package lives at
``/root/robot_ws/src/museum_pointing_selector/museum_pointing_selector/``;
this file lives in ``.../test/``, so ``..`` is exactly the directory
that must be on ``sys.path`` for ``import museum_pointing_selector.x``.
"""

import os
import sys

_SRC_PARENT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
if _SRC_PARENT not in sys.path:
    sys.path.insert(0, _SRC_PARENT)
