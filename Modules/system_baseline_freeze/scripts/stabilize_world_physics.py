#!/usr/bin/env python3
"""Materialize the audited Gazebo 11/AG95 physics compatibility world."""

import argparse
import json
import pathlib

from system_baseline_freeze.physics_compat import (
    PhysicsCompatibilityError,
    stabilize_noetic_ag95_world,
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--audit", required=True)
    arguments = parser.parse_args()
    source = pathlib.Path(arguments.input).resolve()
    output = pathlib.Path(arguments.output).resolve()
    audit_path = pathlib.Path(arguments.audit).resolve()
    if source == output or output.exists() or audit_path.exists():
        raise PhysicsCompatibilityError("OUTPUT_MUST_BE_NEW_AND_DISTINCT")
    transformed, audit = stabilize_noetic_ag95_world(source.read_bytes())
    output.write_bytes(transformed + b"\n")
    audit_path.write_text(
        json.dumps(audit, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
