import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.startup_gate import (  # noqa: E402
    ordered_joint_positions,
    required_controllers_running,
    valid_joint_sample,
)


class GroundDiscoveryStartupGateTest(unittest.TestCase):
    def test_joint_handoff_requires_complete_finite_measured_state(self):
        self.assertTrue(valid_joint_sample(
            ("j1", "j2"), ("j2", "j1"), (2.0, -1.5), (0.4, -0.2)))
        self.assertFalse(valid_joint_sample(
            ("j1", "j2"), ("j1",), (0.0,), (0.0,)))
        self.assertFalse(valid_joint_sample(
            ("j1", "j2"), ("j1", "j2"), (0.0, float("nan")),
            (0.0, 0.0)))

    def test_bootstrap_orders_measured_positions_by_controller_joint_list(self):
        self.assertEqual(
            (1.0, 2.0), ordered_joint_positions(
                ("j1", "j2"), ("j2", "j1"), (2.0, 1.0), (0.1, 0.2)))
        with self.assertRaises(ValueError):
            ordered_joint_positions(
                ("j1", "j2"), ("j1",), (1.0,), (0.0,))

    def test_requires_joint_arm_and_gripper_controllers_running(self):
        controllers = {
            "joint_state_controller": "running",
            "arm_controller": "running",
            "gripper_controller": "running",
        }
        self.assertTrue(required_controllers_running(controllers))
        controllers["arm_controller"] = "initialized"
        self.assertFalse(required_controllers_running(controllers))
        del controllers["gripper_controller"]
        self.assertFalse(required_controllers_running(controllers))

    def test_launch_executes_frozen_node_only_through_runtime_gate(self):
        launch = (PACKAGE / "launch" / "ground_discovery_phase.launch").read_text()
        script = (PACKAGE / "scripts" /
                  "ground_discovery_runtime_gate.py").read_text()
        self.assertIn("launch-prefix", launch)
        self.assertIn("ground_discovery_runtime_gate.py", launch)
        self.assertIn("rospy.Time.now()", script)
        self.assertIn("/controller_manager/list_controllers", script)
        self.assertIn("/joint_states", script)
        self.assertIn("valid_joint_sample", script)
        self.assertIn("FollowJointTrajectoryAction", script)
        self.assertIn("BOOTSTRAP_READY_POSITIONS", script)
        self.assertIn("bootstrap_ready_trajectory", script)
        self.assertIn("TIMEOUT = 25.0", script)
        self.assertIn("os.execv", script)
        self.assertNotIn("set_model", script)
        self.assertNotIn("set_joint", script)


if __name__ == "__main__":
    unittest.main()
