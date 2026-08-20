#!/usr/bin/env python3
from pathlib import Path
import importlib.util
import math
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
MODULES = PACKAGE.parent
BENCHMARK = MODULES / "ground_aerial_benchmark"
BENCHMARK_SOURCE = BENCHMARK / "src"
if str(BENCHMARK_SOURCE) not in sys.path:
    sys.path.insert(0, str(BENCHMARK_SOURCE))

from ground_aerial_benchmark.paper_scenarios import load_paper_scenario


class SmokeContractTest(unittest.TestCase):
    def setUp(self):
        self.config = PACKAGE / "config" / "m4_smoke_scenarios.yaml"
        self.runner = PACKAGE / "scripts" / "run_m4_smoke.py"
        self.single = PACKAGE / "scripts" / "run_m4_single.bash"
        self.monitor = PACKAGE / "scripts" / "m4_smoke_monitor.py"
        self.manifest = PACKAGE / "scripts" / "write_m4_manifest.py"
        self.launch = PACKAGE / "launch" / "m4_trial.launch"

    def test_manifest_pose_binding_rejects_wrong_frame_and_nonplanar_goal(self):
        spec = importlib.util.spec_from_file_location(
            "write_m4_manifest", str(self.manifest))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        selected = {"pose": {"x": 1.0, "y": 2.0, "yaw": 0.4}}
        observed = {
            "frame_id": "odom",
            "position": [1.0, 2.0, 0.0],
            "orientation": [0.0, 0.0, math.sin(0.2), math.cos(0.2)],
        }
        self.assertTrue(module._pose_matches(selected, observed, "odom"))
        observed["frame_id"] = "world"
        self.assertFalse(module._pose_matches(selected, observed, "odom"))
        observed["frame_id"] = "odom"
        observed["orientation"][0] = 0.1
        self.assertFalse(module._pose_matches(selected, observed, "odom"))

    def test_exact_four_directed_scenarios_use_real_geometry(self):
        self.assertTrue(self.config.is_file())
        document = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        self.assertEqual(4, document["expected_count"])
        self.assertEqual(["aerial"], document["strategies"])
        self.assertEqual({
            "clear_nominal", "direct_blocked_side_open",
            "edge_yaw60_reachable", "traversal_barrier_reject",
        }, {item["id"] for item in document["scenarios"]})
        self.assertEqual(
            {"arrived", "e2e_success", "e2e_success", "safe_reject"},
            set(document["expectations"].values()),
        )
        scenarios = {item["id"]: load_paper_scenario(item)
                     for item in document["scenarios"]}
        direct_blocked = scenarios["direct_blocked_side_open"]
        self.assertTrue(direct_blocked.nominal_route_restricted())
        self.assertTrue(direct_blocked.has_clear_frozen_route())
        self.assertEqual("traversal", direct_blocked.obstacles[0].role)
        obstacle = direct_blocked.obstacles[0]
        self.assertAlmostEqual(1.40, obstacle.pose[0])
        self.assertAlmostEqual(0.40, obstacle.pose[1])
        obstacle_min_x = obstacle.pose[0] - obstacle.size[0] / 2.0
        obstacle_max_x = obstacle.pose[0] + obstacle.size[0] / 2.0
        obstacle_min_y = obstacle.pose[1] - obstacle.size[1] / 2.0
        direct_goal_x = direct_blocked.brick_pose[0] - 0.82
        self.assertGreater(obstacle_min_x - 0.52, 0.75)
        self.assertLess(obstacle_min_x, direct_goal_x + 0.52)
        self.assertGreater(obstacle_max_x, direct_goal_x - 0.52)
        self.assertLess(obstacle_min_y, 0.39)
        side_goal = (
            direct_blocked.brick_pose[0] - 0.82 / math.sqrt(2.0),
            direct_blocked.brick_pose[1] - 0.82 / math.sqrt(2.0),
        )
        center_clearance = math.hypot(
            obstacle.pose[0] - side_goal[0],
            obstacle.pose[1] - side_goal[1],
        )
        swept_radius = math.hypot(0.52, 0.39)
        obstacle_radius = math.hypot(
            obstacle.size[0] / 2.0, obstacle.size[1] / 2.0)
        self.assertGreater(center_clearance - swept_radius - obstacle_radius,
                           0.10)
        barrier = scenarios["traversal_barrier_reject"]
        self.assertTrue(barrier.nominal_route_restricted())
        self.assertFalse(barrier.has_clear_frozen_route())

    def test_runner_is_fixed_single_pass_without_retry_or_paper_matrix(self):
        for path in (self.runner, self.single):
            self.assertTrue(path.is_file(), "missing {}".format(path))
        runner = self.runner.read_text(encoding="utf-8")
        for scenario_id in (
            "clear_nominal", "direct_blocked_side_open",
            "edge_yaw60_reachable", "traversal_barrier_reject",
        ):
            self.assertIn(scenario_id, runner)
        self.assertIn("run_m4_single.bash", runner)
        self.assertIn("subprocess.run", runner)
        for forbidden in ("--limit", "retry", "paper_benchmark_matrix.yaml",
                          "run_m31_matrix", "run_m3_matrix"):
            self.assertNotIn(forbidden, runner.lower())

        single = self.single.read_text(encoding="utf-8")
        self.assertIn("m4_smoke_scenarios.yaml", single)
        self.assertIn("m4_trial.launch", single)
        self.assertIn("verify_m32_overlay.py", single)
        self.assertIn("task_aware_approach", single)
        self.assertIn("m4_git_head", single)
        self.assertIn("m4_package_tree", single)
        self.assertIn('export ROS_HOME="${RUN_ROOT}/ros-home"', single)
        self.assertIn('export ROS_LOG_DIR="${RUN_ROOT}/ros-log"', single)
        self.assertIn("rospack profile", single)
        self.assertIn('rospack find ground_aerial_benchmark', single)
        self.assertIn("P450_LEGACY_MODULES=", single)
        self.assertIn("filter_colon_path", single)
        self.assertIn('CMAKE_PREFIX_PATH="$(filter_colon_path', single)
        self.assertIn('ROS_PACKAGE_PATH="$(filter_colon_path', single)
        self.assertIn("roslaunch --files task_aware_approach", single)

    def test_monitor_binds_feasibility_key_goals_and_downstream_safety(self):
        self.assertTrue(self.monitor.is_file())
        source = self.monitor.read_text(encoding="utf-8")
        for token in (
            '"/m4/task_feasibility"',
            '"/bunker/approach_status"',
            '"/move_base/goal"',
            '"/arm_controller/follow_joint_trajectory/goal"',
            '"/ground_pick/status"',
            '"/m4/source_key_relay_status"',
            "measurement_stamp_secs", "measurement_stamp_nsecs",
            "source_seq", "selected_candidate", "move_base_goal_count",
            "arm_goal_count", "NO_TASK_FEASIBLE_CANDIDATE",
            "relay_key_consistent",
        ):
            self.assertIn(token, source)

    def test_trial_selects_m4_downstream_through_default_preserving_mode(self):
        self.assertTrue(self.launch.is_file())
        root = ET.parse(str(self.launch)).getroot()
        includes = root.findall("include")
        self.assertEqual(1, len(includes))
        self.assertIn("m3_trial.launch", includes[0].attrib["file"])
        self.assertIn("$(eval find(", includes[0].attrib["file"])
        arguments = {item.attrib["name"]: item.attrib.get("value")
                     for item in includes[0].findall("arg")}
        self.assertEqual("task_aware", arguments["downstream_mode"])
        self.assertNotIn("downstream_package", arguments)
        self.assertNotIn("downstream_launch", arguments)

        orchestrator = (
            BENCHMARK / "scripts" / "m3_trial_orchestrator.py").read_text()
        self.assertIn('"~downstream_mode", "pose_only"', orchestrator)
        self.assertIn('"task_aware"', orchestrator)
        self.assertIn('"task_aware_approach", "m4_ground_downstream.launch"',
                      orchestrator)
        self.assertIn("self.downstream_package", orchestrator)
        self.assertIn("self.downstream_launch", orchestrator)
        self.assertIn('"/m4/source_key_relay_status"', orchestrator)
        self.assertIn('self.downstream_mode == "task_aware"', orchestrator)
        self.assertIn('self.source_key_relay_status', orchestrator)


if __name__ == "__main__":
    unittest.main()
