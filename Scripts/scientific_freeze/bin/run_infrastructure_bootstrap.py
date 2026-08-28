#!/usr/bin/python3
"""Run one mission-gated infrastructure bootstrap and never release t0."""

import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))

from hermetic_runtime.bootstrap import main


if __name__ == "__main__":
    raise SystemExit(main())
