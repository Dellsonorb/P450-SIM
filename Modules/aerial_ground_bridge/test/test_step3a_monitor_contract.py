#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class Step3AMonitorContractTest(unittest.TestCase):
    def test_monitor_observes_every_required_runtime_source(self):
        monitor = (PACKAGE / "scripts" / "m2_step3a_smoke_monitor.py").read_text()
        for token in (
                "/camera/color/image_raw",
                "/camera/depth/image_rect_raw",
                "/camera/color/camera_info",
                "/camera/depth/camera_info",
                "/brick_rgbd_perception/points",
                "/brick_pose_estimator/pose_debug",
                "/visual_pick/status",
                "/brick_pose",
                "/joint_states",
                "/rosout_agg",
                "/gazebo/get_model_state",
                "/gazebo/get_joint_properties",
                "/controller_manager/list_controllers",
        ):
            self.assertIn(token, monitor)
        for marker in (
                "D435 observation pose reached",
                "[MOVE_PREGRASP]",
                "[VERIFY_GRASP]",
                "[SUCCESS]",
        ):
            self.assertIn(marker, monitor)

    def test_monitor_is_observation_only_and_fail_closed(self):
        monitor = (PACKAGE / "scripts" / "m2_step3a_smoke_monitor.py").read_text()
        self.assertNotIn("rospy.Publisher", monitor)
        self.assertIn("step3a_acceptance_passed", monitor)
        self.assertIn("official_pose_count", monitor)
        self.assertIn("static_base_safe", monitor)
        self.assertIn("os.replace", monitor)
        for forbidden in (
                "/mavros",
                "/aerial_ground_bridge",
                "/one_shot_relay",
                "/approach_pose_generator",
                "/move_base",
                "/ground_pick_orchestrator",
                "/initial_discovery",
        ):
            self.assertIn(forbidden, monitor)

    def test_monitor_is_installed_and_dependencies_are_direct(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        manifest = (PACKAGE / "package.xml").read_text()
        self.assertIn("scripts/m2_step3a_smoke_monitor.py", cmake)
        self.assertIn("<depend>controller_manager_msgs</depend>", manifest)
        self.assertIn("<depend>rosgraph_msgs</depend>", manifest)

    def test_controller_wait_prefix_is_bounded_non_commanding_and_installed(self):
        waiter_path = PACKAGE / "scripts" / "wait_for_controller_then_exec.py"
        self.assertTrue(waiter_path.is_file())
        waiter = waiter_path.read_text()
        self.assertIn("/controller_manager/list_controllers", waiter)
        self.assertIn("arguments.timeout", waiter)
        self.assertIn('item.state == "running"', waiter)
        self.assertIn("os.execvp", waiter)
        self.assertNotIn("rospy.Publisher", waiter)
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        self.assertIn("scripts/wait_for_controller_then_exec.py", cmake)


if __name__ == "__main__":
    unittest.main()
