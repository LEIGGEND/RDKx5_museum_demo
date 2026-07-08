import os
import sys
from pathlib import Path


_PKG_ROOT = Path(__file__).resolve().parents[1]
_SRC_ROOT = _PKG_ROOT.parent

for path in (_PKG_ROOT, _SRC_ROOT / 'museum_pointing_selector'):
    text = str(path)
    if text not in sys.path:
        sys.path.insert(0, text)
