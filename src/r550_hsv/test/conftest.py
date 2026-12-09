"""Pytest configuration ensuring test modules and local package are importable."""

import pathlib
import sys

_TEST_DIR = pathlib.Path(__file__).resolve().parent
_PKG_ROOT = _TEST_DIR.parent

for _p in (str(_TEST_DIR), str(_PKG_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)
