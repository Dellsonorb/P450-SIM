#!/usr/bin/python3
"""Convert a nested runtime audit to a readiness-compatible bootstrap summary."""

import argparse
import json
import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))

from hermetic_runtime.atomic import atomic_write_json
from hermetic_runtime.bootstrap_summary import summarize_bootstrap_audit


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=pathlib.Path,
                        help="nested bootstrap-runtime-audit JSON")
    parser.add_argument("--output", required=True, type=pathlib.Path,
                        help="new flat bootstrap summary JSON")
    arguments = parser.parse_args(argv)

    try:
        source = json.loads(arguments.input.read_text(encoding="utf-8"))
        if not isinstance(source, dict):
            raise ValueError("bootstrap audit root must be a JSON object")
        summary = summarize_bootstrap_audit(source)
        atomic_write_json(arguments.output, summary, overwrite=False)
    except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as exc:
        print(f"bootstrap summary configuration error: {exc}",
              file=sys.stderr)
        return 2

    print("PASS" if summary["complete"] else "BLOCKER")
    return 0 if summary["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
