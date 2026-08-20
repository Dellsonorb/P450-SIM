#!/usr/bin/env python3
"""Adapt frozen Melodic URDF output inside the Noetic compatibility layer."""

import argparse
import subprocess
import sys

from aerial_ground_bridge.ground_overlay import (
    add_revolute_joint_damping,
    GroundOverlayError,
    decode_legacy_bytes_output,
    replace_mobile_plugin_filename,
)


AG95_REVOLUTE_JOINTS = (
    "left_outer_knuckle_joint",
    "right_outer_knuckle_joint",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mobile-plugin-filename")
    parser.add_argument("--ag95-joint-damping", type=float)
    parser.add_argument("sanitizer")
    parser.add_argument("xacro")
    parser.add_argument("arguments", nargs=argparse.REMAINDER)
    arguments = parser.parse_args()
    command = [sys.executable, arguments.sanitizer, arguments.xacro]
    command.extend(arguments.arguments)
    output = subprocess.check_output(command, stderr=subprocess.PIPE)
    xml = decode_legacy_bytes_output(output)
    if arguments.mobile_plugin_filename:
        xml = replace_mobile_plugin_filename(
            xml, arguments.mobile_plugin_filename)
    if arguments.ag95_joint_damping is not None:
        xml = add_revolute_joint_damping(
            xml, AG95_REVOLUTE_JOINTS, arguments.ag95_joint_damping)
    sys.stdout.buffer.write(xml)
    sys.stdout.buffer.write(b"\n")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (GroundOverlayError, OSError, subprocess.CalledProcessError) as error:
        print("NOETIC_GROUND_URDF_REJECTED: {}".format(error), file=sys.stderr)
        raise SystemExit(2)
