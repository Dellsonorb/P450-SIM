#!/usr/bin/python3
"""Aggregate sealed infrastructure evidence into the pre-smoke decision."""

import argparse
import json
import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))

from hermetic_runtime.atomic import atomic_write_json
from hermetic_runtime.readiness import build_readiness_report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, type=pathlib.Path)
    parser.add_argument("--expected-commit", required=True)
    parser.add_argument("--expected-tree", required=True)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    try:
        report = build_readiness_report(
            arguments.manifest,
            expected_commit=arguments.expected_commit,
            expected_tree=arguments.expected_tree)
        atomic_write_json(arguments.output, report, overwrite=False)
    except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as exc:
        print(f"readiness configuration error: {exc}", file=sys.stderr)
        return 2
    print(report["status"])
    return 0 if report["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
