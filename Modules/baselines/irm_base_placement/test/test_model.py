#!/usr/bin/env python3
import json
import math
import pathlib
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
import sys
sys.path.insert(0, str(ROOT / "src"))

from irm_base_placement.model import (  # noqa: E402
    MapError,
    generate_candidates,
    kinematic_identity,
    load_reachability_map,
    normalize_angle,
    rank_feasible,
)


URDF = """<robot name="aubo_test">
  <link name="base"/><link name="arm"/><link name="tool"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="arm"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-1.0" upper="1.0" effort="10" velocity="2"/>
  </joint>
  <joint name="tcp" type="fixed">
    <parent link="arm"/><child link="tool"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/>
  </joint>
</robot>"""


def map_document(identity):
    return {
        "schema_version": 1,
        "robot": {
            "model": "AUBO i5",
            "base_frame": "base",
            "tip_frame": "tool",
            "kinematic_sha256": identity["sha256"],
            "joint_limits": identity["joint_limits"],
        },
        "generation": {
            "method": "moveit_compute_ik_then_state_validity",
            "collision_checking": True,
            "seed_count": 8,
            "urdf_sha256": "0" * 64,
        },
        "target_contract": {
            "orientation_mode": "side_up",
            "dimensions": [0.240, 0.115, 0.053],
            "pregrasp_z": -0.2526,
            "grasp_z": -0.4026,
            "tool_rpy": [0.0, math.pi / 2.0, 0.0],
        },
        "samples": [
            {"id": "r067_y000", "target_x": 0.67, "target_y": 0.0,
             "relative_tool_yaw": 0.0, "successful_seeds": 8,
             "tested_seeds": 8, "reachability": 1.0,
             "joint_margin": 0.60},
            {"id": "r062_yp90", "target_x": 0.62, "target_y": 0.0,
             "relative_tool_yaw": math.pi / 2.0,
             "successful_seeds": 5, "tested_seeds": 8,
             "reachability": 0.625, "joint_margin": 0.45},
        ],
    }


class KinematicIdentityTest(unittest.TestCase):
    def test_identity_contains_chain_and_joint_limits(self):
        actual = kinematic_identity(URDF, "base", "tool")
        self.assertEqual(["j1", "tcp"],
                         [item["name"] for item in actual["chain"]])
        self.assertEqual({"lower": -1.0, "upper": 1.0},
                         actual["joint_limits"]["j1"])
        self.assertEqual(64, len(actual["sha256"]))

    def test_unconnected_tip_fails_closed(self):
        with self.assertRaisesRegex(MapError, "chain"):
            kinematic_identity(URDF, "base", "missing")


class ReachabilityMapTest(unittest.TestCase):
    def setUp(self):
        self.identity = kinematic_identity(URDF, "base", "tool")

    def load(self, document=None):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "map.json"
            path.write_text(json.dumps(document or map_document(self.identity)))
            return load_reachability_map(path, self.identity)

    def test_loads_map_bound_to_current_kinematics(self):
        reachability = self.load()
        self.assertEqual(2, len(reachability.samples))
        self.assertEqual("side_up", reachability.orientation_mode)
        self.assertEqual(
            "moveit_compute_ik_then_state_validity",
            reachability.document["generation"]["method"])

    def test_rejects_kinematic_identity_mismatch(self):
        document = map_document(self.identity)
        document["robot"]["kinematic_sha256"] = "f" * 64
        with self.assertRaisesRegex(MapError, "kinematic"):
            self.load(document)

    def test_rejects_unreachable_or_inconsistent_sample(self):
        document = map_document(self.identity)
        document["samples"][0]["successful_seeds"] = 9
        with self.assertRaisesRegex(MapError, "seed"):
            self.load(document)


class CandidateTest(unittest.TestCase):
    def setUp(self):
        identity = kinematic_identity(URDF, "base", "tool")
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "map.json"
            path.write_text(json.dumps(map_document(identity)))
            self.reachability = load_reachability_map(path, identity)

    def test_inverse_transform_places_arm_target_at_brick(self):
        candidates = generate_candidates(
            (1.30, 0.20, 0.0), self.reachability,
            arm_mount=(0.15, 0.0), minimum_reachability=0.5)
        direct = candidates[0]
        self.assertAlmostEqual(0.48, direct.x, places=9)
        self.assertAlmostEqual(0.20, direct.y, places=9)
        self.assertAlmostEqual(0.0, direct.yaw, places=9)
        side = candidates[1]
        self.assertAlmostEqual(1.30, side.x, places=9)
        self.assertAlmostEqual(0.97, side.y, places=9)
        self.assertAlmostEqual(-math.pi / 2.0, side.yaw, places=9)
        self.assertAlmostEqual(math.pi / 2.0,
                               normalize_angle(0.0 - side.yaw), places=9)

    def test_ranking_is_reachability_first_then_joint_margin_then_path(self):
        candidates = generate_candidates(
            (1.30, 0.0, 0.0), self.reachability, (0.15, 0.0), 0.5)
        ranked = rank_feasible([
            (candidates[1], 0.2, 0.1),
            (candidates[0], 4.0, 2.0),
        ])
        self.assertEqual("r067_y000", ranked[0][0].identifier)


if __name__ == "__main__":
    unittest.main()
