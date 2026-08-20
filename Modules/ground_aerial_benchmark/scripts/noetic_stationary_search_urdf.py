#!/usr/bin/env python3
"""Build the frozen Ground stationary-search URDF under ROS Noetic.

The authoritative helper runs under Python 2 and receives text from its
sanitizer.  Under Python 3 that sanitizer emits a bytes representation.  This
overlay-only adapter decodes that compatibility artifact, then calls the
unchanged Ground V0.4 world/odom normalizer.
"""

import subprocess
import sys
import xml.etree.ElementTree as ET

from aerial_ground_bridge.ground_overlay import decode_legacy_bytes_output
from brick_initial_discovery.stationary_urdf import normalize_ground_odom
from ground_aerial_benchmark.runtime_quiescence import (
    disable_controlled_subtree_gravity,
    namespace_search_camera_plugins,
)


CONTROLLED_ARM_JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)


def main():
    if len(sys.argv) < 3:
        raise SystemExit(
            "usage: noetic_stationary_search_urdf.py sanitizer xacro [args]")
    output = subprocess.check_output(
        [sys.executable, sys.argv[1], sys.argv[2]] + sys.argv[3:],
        stderr=subprocess.PIPE)
    root = normalize_ground_odom(ET.fromstring(
        decode_legacy_bytes_output(output)))
    root = namespace_search_camera_plugins(root)
    disable_controlled_subtree_gravity(root, CONTROLLED_ARM_JOINTS)
    sys.stdout.buffer.write(ET.tostring(root, encoding="utf-8"))
    sys.stdout.buffer.write(b"\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
