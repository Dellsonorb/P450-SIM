#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class PreflightRosContractTest(unittest.TestCase):
    def test_gate_requires_armed_before_start_and_visibility_before_sampling(self):
        source = (PACKAGE / "scripts" / "shared_world_preflight_gate.py").read_text()
        arm = source.index("/m2/one_shot_relay/arm")
        start = source.index("/m1_aerial_viewpoint_mission/start")
        self.assertLess(arm, start)
        for token in (
            "/m2/raw_viewpoint_state",
            "/m1/viewpoint_state",
            "SAMPLING:",
            "/gazebo/get_model_state",
            "camera/color/camera_info",
            "lookup_transform",
            "check_optical_visibility",
            "p450_world_pose",
            "relay_armed",
            "PREFLIGHT_FAILED",
        ):
            self.assertIn(token, source)

    def test_gate_is_installed_and_dependencies_are_declared(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        manifest = (PACKAGE / "package.xml").read_text()
        self.assertIn("scripts/shared_world_preflight_gate.py", cmake)
        for dependency in ("gazebo_msgs", "sensor_msgs"):
            self.assertIn(dependency, manifest)

    def test_gate_waits_for_all_spawned_models_instead_of_sampling_once(self):
        source = (PACKAGE / "scripts" / "shared_world_preflight_gate.py").read_text()
        self.assertIn("def _wait_model_pose", source)
        self.assertIn("MODEL_WAIT_TIMEOUT", source)
        callback = source.split("def _wait_model_pose", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("while not rospy.is_shutdown()", callback)
        self.assertIn("rospy.rostime.wallsleep", callback)

    def test_relay_armed_observation_is_latched_across_audit_events(self):
        source = (PACKAGE / "scripts" / "shared_world_preflight_gate.py").read_text()
        callback = source.split("def _relay_cb", 1)[1].split("\n    def ", 1)[0]
        self.assertIn('if self.relay_state in ("ARMED", "FORWARDED")', callback)
        self.assertNotIn('self.relay_armed = self.relay_state in', callback)


if __name__ == "__main__":
    unittest.main()
