#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class OneShotRosContractTest(unittest.TestCase):
    def test_node_topics_service_and_nonlatched_output_are_explicit(self):
        source = (PACKAGE / "scripts" / "one_shot_relay_node.py").read_text()
        for token in (
            "/ground_pick/known_brick_pose",
            "/ground_pick/aerial_bridge/status",
            "/m2/approach_known_brick_pose",
            "/m2/one_shot_relay/status",
            "/m2/one_shot_relay/arm",
            "latch=False",
            "copy.deepcopy",
            "rospy.Time.now()",
        ):
            self.assertIn(token, source)

    def test_cmake_installs_relay_and_manifest_declares_service_dependency(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        manifest = (PACKAGE / "package.xml").read_text()
        self.assertIn("scripts/one_shot_relay_node.py", cmake)
        self.assertIn("std_srvs", manifest)


if __name__ == "__main__":
    unittest.main()
