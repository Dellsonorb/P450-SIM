#!/usr/bin/env python3
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]


class DenseSweepRuntimeContractTest(unittest.TestCase):
    def setUp(self):
        self.node = PACKAGE / "scripts" / "dense_feasibility_sweep_node.py"
        self.runner = PACKAGE / "scripts" / "run_dense_feasibility_sweep.bash"
        self.launch = PACKAGE / "launch" / "dense_feasibility_sweep.launch"

    def test_sweep_is_read_only_and_independent_of_m4_candidate_selection(self):
        self.assertTrue(self.node.is_file())
        source = self.node.read_text(encoding="utf-8")
        for required in (
                "generate_dense_candidates", "summarize_dense_sweep",
                "OccupancyGrid", "GetPlan", "candidate_is_clear",
                "path_sweep_avoids_target", "manipulation_metrics",
                "observability_metrics", "candidate_bearing_is_supported",
                "GetModelState", "validate_plan_geometry",
                "validate_optional_path_frame"):
            self.assertIn(required, source)
        for forbidden in (
                "generate_candidates(", "select_candidate(",
                "rospy.Publisher", "MoveBaseGoal", "SimpleActionClient"):
            self.assertNotIn(forbidden, source)

    def test_launch_uses_same_gazebo_ground_navigation_and_real_obstacle(self):
        self.assertTrue(self.launch.is_file())
        root = ET.parse(str(self.launch)).getroot()
        text = self.launch.read_text(encoding="utf-8")
        for required in (
                "gazebo_ros", "empty_world.launch",
                "frozen_ground_complete_noetic.launch",
                'name="start_pose_only_approach" value="false"',
                "spawn_dense_sweep_brick", "spawn_dense_sweep_obstacle",
                "dense_feasibility_sweep_node.py"):
            self.assertIn(required, text)
        self.assertNotIn("task_aware_approach_node.py", text)
        self.assertNotIn("m4_ground_downstream.launch", text)
        substituted_lists = root.findall(
            ".//rosparam[@subst_value='true']")
        self.assertEqual(
            {item.attrib.get("param") for item in substituted_lists},
            {"brick_pose", "obstacle_pose", "obstacle_size"})

    def test_runner_pins_provenance_and_only_accepts_one_scenario(self):
        self.assertTrue(self.runner.is_file())
        source = self.runner.read_text(encoding="utf-8")
        for required in (
                "direct_blocked_side_open", "verify_m32_overlay.py",
                "render_m32_trial_inputs.py", "dense_feasibility_sweep.launch",
                "ground_authority_commit", "ground_commit",
                "m4_git_head", "scenario_hash", "parameter_sha256"):
            self.assertIn(required, source)
        self.assertNotIn("run_m4_smoke.py", source)
        self.assertLess(source.index("export PYTHONPATH="),
                        source.index("verify_m32_overlay.py"))

    def test_catkin_installs_diagnostic_node_and_runner(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("scripts/dense_feasibility_sweep_node.py", cmake)
        self.assertIn("scripts/run_dense_feasibility_sweep.bash", cmake)


if __name__ == "__main__":
    unittest.main()
