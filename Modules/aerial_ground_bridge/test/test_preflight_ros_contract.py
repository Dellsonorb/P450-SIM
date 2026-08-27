#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class PreflightRosContractTest(unittest.TestCase):
    def test_gate_requires_armed_and_t0_before_start_without_runtime_target_gt(self):
        source = (PACKAGE / "scripts" / "shared_world_preflight_gate.py").read_text()
        coordinate = source.split("def _coordinate_start", 1)[1].split(
            "def _release_sampling", 1)[0]
        arm = coordinate.index("self.arm_relay()")
        t0 = coordinate.index("self.mark_t0()")
        start = coordinate.index("self.start_mission()")
        self.assertLess(arm, start)
        self.assertLess(t0, start)
        for token in (
            "/m2/raw_viewpoint_state",
            "/m1/viewpoint_state",
            "SAMPLING:",
            "/gazebo/get_model_state",
            "camera/color/camera_info",
            "relay_armed",
            "PREFLIGHT_FAILED",
        ):
            self.assertIn(token, source)
        runtime = source.split("def _release_sampling", 1)[1].split(
            "def _raw_state_cb", 1)[0]
        self.assertNotIn("get_model_state", runtime)
        self.assertNotIn("lookup_transform", runtime)
        self.assertNotIn("check_optical_visibility", runtime)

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
