#!/usr/bin/env python3
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
EXPECTED = ("side_obstacle", "corridor", "single_view_shadow")
VIEW_IDS = ("north_center", "north_east", "corridor_east")


def _load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class M5Step3ContractTest(unittest.TestCase):
    def setUp(self):
        self.config = ROOT / "config" / "m5_step3_smoke_scenarios.yaml"
        self.p450 = ROOT / "launch" / "p450_m5_step3_existing_gazebo.launch"
        self.source = ROOT / "launch" / "m5_step3_aerial_source.launch"
        self.ground = ROOT / "launch" / "m5_step3_ground_downstream.launch"
        self.trial = ROOT / "launch" / "m5_step3_trial.launch"
        self.renderer = ROOT / "scripts" / "render_m5_step3_trial_inputs.py"
        self.orchestrator = ROOT / "scripts" / "m5_step3_trial_orchestrator.py"
        self.monitor = ROOT / "scripts" / "m5_step3_smoke_monitor.py"
        self.manifest = ROOT / "scripts" / "write_m5_step3_manifest.py"
        self.single = ROOT / "scripts" / "run_m5_step3_single.bash"
        self.runner = ROOT / "scripts" / "run_m5_step3_smoke.py"

    def test_matrix_is_exactly_three_executable_directed_scenes(self):
        document = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        self.assertEqual(3, document["expected_count"])
        self.assertEqual(["aerial"], document["strategies"])
        self.assertEqual(list(EXPECTED), [
            item["id"] for item in document["scenarios"]
        ])
        self.assertEqual(
            {item: "e2e_success" for item in EXPECTED},
            document["expectations"],
        )
        shadow = document["scenarios"][2]
        self.assertEqual("O0T0", shadow["condition"])
        self.assertEqual("occlusion", shadow["obstacles"][0]["role"])
        screen = shadow["obstacles"][0]
        screen_near_y = abs(screen["pose"][1]) - screen["size"][1] / 2.0
        self.assertGreater(screen_near_y, 0.50)

    def test_shadow_geometry_is_not_removed_after_aerial_measurement(self):
        source = self.orchestrator.read_text(encoding="utf-8")
        self.assertNotIn("self._remove_occlusion_obstacles()", source)
        self.assertNotIn("self._wait_occlusion_costmap_clear()", source)

    def test_shadow_runtime_uses_non_paper_aerial_occlusion_contract(self):
        renderer = _load_module(self.renderer, "m5_step3_shadow_renderer_test")
        with tempfile.TemporaryDirectory() as directory:
            renderer.render(self.config, "single_view_shadow", Path(directory))
            runtime = yaml.safe_load(
                (Path(directory) / "scenario.yaml").read_text(
                    encoding="utf-8"))
            world = (Path(directory) / "world.sdf").read_text(
                encoding="utf-8")
        self.assertNotIn("condition", runtime)
        self.assertEqual("Medium", runtime["difficulty"])
        self.assertEqual("medium_occluder", runtime["occluder"]["model"])
        self.assertAlmostEqual(0.95, runtime["occluder"]["pose"][1])
        self.assertIn("medium_occluder", world)

    def test_renderer_outputs_three_unique_brick_facing_viewpoints(self):
        renderer = _load_module(self.renderer, "m5_step3_renderer_test")
        with tempfile.TemporaryDirectory() as directory:
            payload = renderer.render(
                self.config, "side_obstacle", Path(directory)
            )
            aerial = yaml.safe_load(
                (Path(directory) / "aerial-scenario.yaml").read_text(
                    encoding="utf-8")
            )
            viewpoint = yaml.safe_load(
                (Path(directory) / "viewpoint.yaml").read_text(encoding="utf-8")
            )
        self.assertEqual({
            "scenario_id", "models", "bunker_pose", "brick_pose",
            "p450_initial", "viewpoint", "geometry", "camera",
        }, set(aerial))
        self.assertNotIn("viewpoints", aerial)
        views = viewpoint["viewpoints"]
        self.assertEqual(list(VIEW_IDS), [item["id"] for item in views])
        self.assertEqual(3, len({tuple(item["position"]) for item in views}))
        brick = payload["brick_pose"]
        world_poses = payload["viewpoint_world_poses"]
        self.assertAlmostEqual(brick[0], world_poses[0][0])
        self.assertAlmostEqual(brick[1] + 1.8, world_poses[0][1])
        self.assertAlmostEqual(brick[0] + 3.05, world_poses[-1][0])
        self.assertAlmostEqual(brick[1], world_poses[-1][1])
        for item, world in zip(views[:-1], world_poses[:-1]):
            expected_yaw = (math.atan2(
                brick[1] - world[1], brick[0] - world[0]
            ) + renderer.CAMERA_YAW_BIAS)
            error = abs((item["yaw"] - expected_yaw + math.pi) %
                        (2.0 * math.pi) - math.pi)
            self.assertLess(error, 1e-9)
        final = views[-1]
        final_world = world_poses[-1]
        expected_final_yaw = (math.atan2(
            brick[1] - final_world[1], brick[0] - final_world[0]
        ) + renderer.CAMERA_YAW_BIAS + renderer.CORRIDOR_LIDAR_YAW_OFFSET)
        final_error = abs((final["yaw"] - expected_final_yaw + math.pi) %
                          (2.0 * math.pi) - math.pi)
        self.assertLess(final_error, 1e-9)
        self.assertTrue(viewpoint["hold_after_last_sample"])
        self.assertEqual(
            world_poses[0],
            [*aerial["viewpoint"]["world_pose"]],
        )

    def test_source_uses_existing_prometheus_stack_and_step3_mapper_overlay(self):
        for path in (self.p450, self.source, self.ground, self.trial):
            ET.parse(str(path))
        combined = self.p450.read_text(encoding="utf-8") + \
            self.source.read_text(encoding="utf-8")
        self.assertIn("p450_m5_step2_existing_gazebo.launch", combined)
        self.assertIn("hold_after_last_sample", combined)
        self.assertIn("aerial_traversability_node.py", combined)
        self.assertIn("config/traversability.yaml", combined)
        self.assertIn("config/multiview.yaml", combined)
        self.assertIn("aerial_ground_bridge.launch", combined)
        self.assertIn("aerial_viewpoint_mission_multiview.py", combined)
        self.assertNotIn("empty_world.launch", combined)

    def test_step3_uses_unique_current_source_viewpoint_entrypoint(self):
        step2 = (ROOT / "launch" /
                 "p450_m5_step2_existing_gazebo.launch").read_text(
                     encoding="utf-8")
        self.assertIn('name="viewpoint_node_type"', step2)
        self.assertIn('default="aerial_viewpoint_mission.py"', step2)
        self.assertIn('type="$(arg viewpoint_node_type)"', step2)
        entrypoint = (ROOT.parent / "brick_aerial_perception" / "scripts" /
                      "aerial_viewpoint_mission_multiview.py")
        self.assertTrue(entrypoint.exists())
        self.assertIn("aerial_viewpoint_mission.py",
                      entrypoint.read_text(encoding="utf-8"))

    def test_ground_wrapper_includes_frozen_step2_downstream_only(self):
        text = self.ground.read_text(encoding="utf-8")
        self.assertIn("m5_step2_ground_downstream.launch", text)
        self.assertIn("task_aware_approach_multiview_node.py", text)
        for forbidden in (
            "task_aware_approach_node.py",
            "m5_task_aware.yaml",
            "move_group",
            "aerial_traversability_node.py",
        ):
            self.assertNotIn(forbidden, text)

    def test_step3_wrapper_only_uses_padded_footprint_for_self_exclusion(self):
        step2 = (ROOT / "launch" /
                 "m5_step2_ground_downstream.launch").read_text(
                     encoding="utf-8")
        self.assertIn('name="approach_node_type"', step2)
        self.assertIn('default="task_aware_approach_node.py"', step2)
        self.assertIn('type="$(arg approach_node_type)"', step2)
        wrapper = ROOT / "scripts" / "task_aware_approach_multiview_node.py"
        self.assertTrue(wrapper.exists())
        source = wrapper.read_text(encoding="utf-8")
        self.assertIn("class MultiViewTaskAwareApproachNode", source)
        self.assertIn("self_footprint=self.footprint", source)
        self.assertNotIn("self_footprint=self.robot_body_footprint", source)

    def test_trial_starts_one_world_and_step3_orchestrator(self):
        text = self.trial.read_text(encoding="utf-8")
        self.assertEqual(1, text.count("empty_world.launch"))
        self.assertIn("m5_step3_trial_orchestrator.py", text)
        self.assertIn("m5_step3_smoke_monitor.py", text)
        self.assertNotIn("m5_step2_trial_orchestrator.py", text)

    def test_orchestrator_requires_all_views_and_exact_final_pair_before_handoff(self):
        source = self.orchestrator.read_text(encoding="utf-8")
        for token in (
            "M5Step2TrialOrchestrator",
            '"/m1/viewpoint_sequence_status"',
            "expected_viewpoint_ids",
            "mission_generation",
            "evidence_viewpoints",
            "view_frame_counts",
            "active_viewpoint",
            "exact_pair",
            "_wait_multiview_ready_pair",
            "after_ros",
            "stamp_ns <= int(round(after_ros * 1e9))",
            "m5_step3_aerial_source.launch",
            "m5_step3_ground_downstream.launch",
            "_accepted_aerial_pose",
            "self.source_gate.offer",
        ):
            self.assertIn(token, source)
        run = source.split("def _run_aerial_source", 1)[1].split(
            "def _build_result", 1
        )[0]
        self.assertLess(run.index("_accepted_aerial_pose"),
                        run.index("_wait_multiview_ready_pair"))
        self.assertLess(run.index("_wait_multiview_ready_pair"),
                        run.index("_publish_coarse_once"))
        self.assertEqual(1, run.count("_publish_coarse_once()"))
        build = source.split("def _build_result", 1)[1]
        self.assertIn('self.m5_pair_audit["sequence"]', build)
        self.assertIn('"viewpoint_sequence_terminal_status"', build)
        for forbidden in (
            'Publisher("/ground_pick/known_brick_pose"',
            'Publisher("/m3/raw_aerial_coarse"',
            "SetModelState",
        ):
            self.assertNotIn(forbidden, source)

    def test_monitor_binds_per_view_exact_pairs_and_cell_identity(self):
        source = self.monitor.read_text(encoding="utf-8")
        for token in (
            '"/m5/aerial_traversability"',
            '"/m5/status"',
            '"/m1/viewpoint_sequence_status"',
            '"/m4/task_feasibility"',
            "view_snapshots",
            "occupied_indices",
            "occupied_index_sha256",
            "free_indices",
            "free_index_sha256",
            "free_count",
            "unknown_count",
            "mission_generation",
            "matched_pair_stamps_ns",
            "terminal_feasibility",
        ):
            self.assertIn(token, source)

    def test_manifest_uses_pure_strict_acceptance_and_hashes_artifacts(self):
        source = self.manifest.read_text(encoding="utf-8")
        for token in (
            "evaluate_step3",
            "viewpoint.yaml",
            "provenance.json",
            "result.json",
            "m5-audit.json",
            "artifact_sha256",
            "scenario_id",
            "launch_exit_code",
            "accepted",
            "ranking",
        ):
            self.assertIn(token, source)

    def test_runner_is_fixed_to_three_and_single_binds_frozen_ground(self):
        single = self.single.read_text(encoding="utf-8")
        runner = self.runner.read_text(encoding="utf-8")
        for token in (
            "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
            "f452de316a11abd9259ce1139b37d7edc1625e31",
            "verify_m32_overlay.py",
            "m5_step3_trial.launch",
            "render_m5_step3_trial_inputs.py",
            "write_m5_step3_manifest.py",
            "package_source_sha256",
            "repo_clean_at_launch",
            "roslib.packages.find_node",
            "aerial_viewpoint_mission_multiview.py",
        ):
            self.assertIn(token, single)
        self.assertIn("EXPECTED_SCENARIOS", runner)
        self.assertIn("side_obstacle", runner)
        self.assertIn("single_view_shadow", runner)
        for forbidden in ("--limit", "--skip", "--retry"):
            self.assertNotIn(forbidden, runner)


if __name__ == "__main__":
    unittest.main()
