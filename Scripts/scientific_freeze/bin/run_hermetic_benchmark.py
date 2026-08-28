#!/usr/bin/python3
import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))
from hermetic_runtime import runtime_entry


if __name__ == "__main__":
    raise SystemExit(runtime_entry.main())
