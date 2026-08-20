#!/usr/bin/env python3

import pathlib
import unittest

import yaml
from catkin_pkg.package import parse_package


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class RosContractTest(unittest.TestCase):
    def test_manifest_declares_direct_build_runtime_and_test_dependencies(self):
        package = parse_package(str(PACKAGE / "package.xml"))
        package.validate()
        build = {dependency.name for dependency in package.build_depends}
        execute = {dependency.name for dependency in package.exec_depends}
        self.assertTrue({"geometry_msgs", "rospy", "std_msgs", "tf2_ros"}.issubset(build))
        self.assertTrue({"geometry_msgs", "rospy", "std_msgs", "tf2_ros"}.issubset(execute))
        self.assertIn("rostest", {dependency.name for dependency in package.test_depends})

    def test_cmake_loads_rostest_macro_before_registering_runtime_test(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        find_index = cmake.index("find_package(rostest REQUIRED)")
        add_index = cmake.index("add_rostest(test/m2_bridge_smoke.test)")
        self.assertLess(find_index, add_index)

    def test_bridge_contract_uses_measurement_stamp_and_fail_closed_topics(self):
        source = (PACKAGE / "scripts" / "aerial_ground_bridge_node.py").read_text()
        core = (PACKAGE / "src" / "aerial_ground_bridge" / "bridge_core.py").read_text()
        for token in (
            "/m1_aerial_brick_pose/brick_pose",
            "/m1_aerial_brick_pose/quality_status",
            "/m1/viewpoint_state",
            "/ground_pick/known_brick_pose",
            "/ground_pick/aerial_perception_quality",
            "/ground_pick/aerial_bridge/status",
            "lookup_transform(",
            "pose_message.header.stamp",
            "frame_id=pose_message.header.frame_id,",
            "validated.frame_id,",
            "output_seq = int(message.header.seq)",
            "output_seq=output_seq",
            "rospy.Time.now()",
            "threading.RLock",
            "TF_MISSING",
        ):
            self.assertIn(token, source)
        for reason in ("INVALID_QUATERNION", "UNTRUSTED_FRAME", "DUPLICATE"):
            self.assertIn(reason, core)
        self.assertNotIn("rospy.Time(0)", source)
        self.assertNotIn('pose_message.header.frame_id.lstrip("/")', source)
        self.assertIn("latch=False", source)
        self.assertIn("latch=True", source)

    def test_viewpoint_state_is_audit_only(self):
        source = (PACKAGE / "scripts" / "aerial_ground_bridge_node.py").read_text()
        callback = source.split("def _viewpoint_state_cb", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self.audit_viewpoint_state", callback)
        for forbidden in ("reject", "return", "sampling", "SAMPLING"):
            self.assertNotIn(forbidden, callback.lower())
        self.assertNotIn("viewpoint_state", (
            PACKAGE / "src" / "aerial_ground_bridge" / "bridge_core.py"
        ).read_text())

    def test_bridge_config_is_explicit_and_has_no_frame_fallback(self):
        config = yaml.safe_load((PACKAGE / "config" / "bridge.yaml").read_text())
        self.assertEqual("world", config["trusted_source_frame"])
        self.assertEqual("odom", config["target_frame"])
        self.assertGreater(config["max_pose_age"], 0.0)
        self.assertGreater(config["future_tolerance"], 0.0)
        self.assertGreater(config["pairing_window"], 0.0)

    def test_production_launch_never_starts_calibration_or_ground_pipeline(self):
        launch = (PACKAGE / "launch" / "aerial_ground_bridge.launch").read_text()
        combined = launch.lower()
        self.assertIn("aerial_ground_bridge_node.py", launch)
        self.assertNotIn("calibration_tf_publisher", launch)
        for forbidden in ("approach", "navigation", "move_base", "pick", "bunker", "aubo"):
            self.assertNotIn(forbidden, combined)

    def test_smoke_launch_requires_an_explicit_calibration_file(self):
        launch = (PACKAGE / "launch" / "m2_smoke.launch").read_text()
        self.assertIn("calibration_file", launch)
        self.assertIn("calibration_tf_publisher.py", launch)
        self.assertIn("aerial_ground_bridge.launch", launch)
        self.assertNotIn('default=""', launch)


if __name__ == "__main__":
    unittest.main()
