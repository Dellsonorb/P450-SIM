#!/usr/bin/python3
"""Atomically write the exact frozen static runtime-plugin contract."""

from __future__ import annotations

import argparse
import json
import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))

from hermetic_runtime.atomic import atomic_write_json
from hermetic_runtime.plugin_contract import (
    FrozenRuntimeInputs,
    audit_frozen_runtime_plugins,
)


def parser() -> argparse.ArgumentParser:
    value = argparse.ArgumentParser(description=__doc__)
    value.add_argument("--candidate-root", type=pathlib.Path, required=True)
    value.add_argument("--clean-devel", type=pathlib.Path, required=True)
    value.add_argument("--ground-overlay", type=pathlib.Path, required=True)
    value.add_argument("--px4-root", type=pathlib.Path, required=True)
    value.add_argument("--expected-candidate-head", required=True)
    value.add_argument("--output", type=pathlib.Path, required=True)
    value.add_argument("--ros-root", type=pathlib.Path,
                       default=pathlib.Path("/opt/ros/noetic"))
    value.add_argument(
        "--gazebo-system-plugin-root", type=pathlib.Path,
        default=pathlib.Path("/usr/lib/x86_64-linux-gnu/gazebo-11/plugins"))
    value.add_argument("--stable-world", type=pathlib.Path)
    return value


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    report = audit_frozen_runtime_plugins(FrozenRuntimeInputs(
        candidate_root=args.candidate_root,
        clean_devel=args.clean_devel,
        ground_overlay=args.ground_overlay,
        px4_root=args.px4_root,
        expected_candidate_head=args.expected_candidate_head,
        ros_root=args.ros_root,
        gazebo_system_plugin_root=args.gazebo_system_plugin_root,
        stable_world=args.stable_world,
    ))
    atomic_write_json(args.output, report)
    print(json.dumps({
        "active_plugin_occurrence_count":
            report["active_plugin_occurrence_count"],
        "blocking": report["blocking"],
        "logical_consumer_group_count":
            report["logical_consumer_group_count"],
        "output": str(args.output),
        "required_missing_count": report["required_missing_count"],
        "unique_library_count": report["unique_library_count"],
    }, sort_keys=True))
    return 1 if report["blocking"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
