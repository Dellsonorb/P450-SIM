#!/usr/bin/env python3
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
EXPECTED = ("clear", "side_obstacle", "corridor", "fully_blocked")
GROUND_AUTHORITY = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_OVERLAY = "f452de316a11abd9259ce1139b37d7edc1625e31"


class M5Step2SmokeContractTest(unittest.TestCase):
    def setUp(self):
        self.config = ROOT / "config" / "m5_step2_smoke_scenarios.yaml"
        self.source = ROOT / "launch" / "m5_step2_aerial_source.launch"
        self.ground = ROOT / "launch" / "m5_step2_ground_downstream.launch"
        self.trial = ROOT / "launch" / "m5_step2_trial.launch"
        self.orchestrator = ROOT / "scripts" / "m5_step2_trial_orchestrator.py"
        self.monitor = ROOT / "scripts" / "m5_step2_smoke_monitor.py"
        self.single = ROOT / "scripts" / "run_m5_step2_single.bash"
        self.runner = ROOT / "scripts" / "run_m5_step2_smoke.py"
        self.manifest = ROOT / "scripts" / "write_m5_step2_manifest.py"
        self.renderer = ROOT / "scripts" / "render_m5_step2_trial_inputs.py"

    def test_matrix_is_exactly_four_directed_cases(self):
        document = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        self.assertEqual(4, document["expected_count"])
        self.assertEqual(list(EXPECTED),
                         [item["id"] for item in document["scenarios"]])
        self.assertEqual(
            {"clear": "e2e_success", "side_obstacle": "e2e_success",
             "corridor": "e2e_success", "fully_blocked": "safe_reject"},
            document["expectations"],
        )
        self.assertEqual(["aerial"], document["strategies"])

    def test_obstacle_smoke_viewpoints_observe_surface_normal_and_brick(self):
        document = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        scenarios = {item["id"]: item for item in document["scenarios"]}
        for scenario_id in ("side_obstacle", "fully_blocked"):
            scenario = scenarios[scenario_id]
            brick = scenario["brick_pose"]
            p450 = scenario["viewpoint_world_pose"]
            self.assertAlmostEqual(0.50, p450[0] - brick[0], places=6)
            self.assertAlmostEqual(1.80, p450[1] - brick[1], places=6)
            self.assertAlmostEqual(1.26, p450[2], places=6)
            self.assertAlmostEqual(-1.621744, p450[3], places=6)
            self.assertEqual(p450[:2], scenario["p450_initial"][:2])
            self.assertAlmostEqual(1.05,
                                   scenario["viewpoint_command_pose"][2],
                                   places=6)

        side = scenarios["side_obstacle"]["obstacles"][0]
        self.assertEqual([1.25, -0.82, 0.30, 0.0], side["pose"])
        self.assertEqual([0.60, 0.60, 0.60], side["size"])
        # The side fixture must leave the nominal straight approach physically
        # clear for the real padded BUNKER half-width (0.37 + 0.02 m).  It may
        # still obstruct southern alternatives, but must not create a contact
        # that invalidates the scenario's expected downstream-success contract.
        obstacle_near_y = abs(float(side["pose"][1])) - 0.5 * float(side["size"][1])
        self.assertGreater(obstacle_near_y, 0.37 + 0.02)

    def test_source_reuses_m5_sensor_stack_without_starting_a_second_world(self):
        root = ET.parse(str(self.source)).getroot()
        text = (self.source.read_text(encoding="utf-8") +
                (ROOT / "launch" /
                 "p450_m5_step2_existing_gazebo.launch").read_text(
                     encoding="utf-8"))
        self.assertNotIn("empty_world.launch", text)
        for token in (
            "p450_D435i_mid360", "aerial_traversability_node.py",
            "aerial_ground_bridge.launch", "one_shot_relay_node.py",
            "shared_world_preflight_gate.py", "sample_duration",
            "/m3/raw_aerial_coarse",
        ):
            self.assertIn(token, text)
        self.assertEqual([], [item for item in root.iter("param")
                              if item.attrib.get("name") == "manual_pose"])

    def test_p450_wrapper_disables_incompatible_post_landing_px4_reload(self):
        wrapper = (ROOT / "launch" /
                   "p450_m5_step2_existing_gazebo.launch").read_text(
                       encoding="utf-8")
        self.assertIn("enable_px4_params_load", wrapper)
        self.assertIn('value="false"', wrapper)
        self.assertIn("MAVLink lockstep", wrapper)

    def test_ground_wrapper_loads_frozen_m4_then_only_m5_overlay(self):
        text = self.ground.read_text(encoding="utf-8")
        for token in (
            "shared_ground_downstream.launch", "start_pose_only_approach",
            "restamped_source_key_relay_node.py",
            "task_aware_approach.yaml", "m5_task_aware.yaml",
            "task_aware_approach_node.py",
            "m5_approach_status_barrier_node.py",
            "/m5/internal_approach_status",
        ):
            self.assertIn(token, text)
        self.assertNotIn("aerial_traversability_node.py", text)
        self.assertNotIn("move_group", text)

    def test_trial_has_one_world_and_uses_overlay_orchestrator(self):
        text = self.trial.read_text(encoding="utf-8")
        self.assertEqual(1, text.count("empty_world.launch"))
        self.assertIn("m5_step2_trial_orchestrator.py", text)
        self.assertIn("m5_step2_smoke_monitor.py", text)
        self.assertIn("m4_smoke_monitor.py", text)
        self.assertNotIn("m3_trial.launch", text)

    def test_orchestrator_reuses_frozen_m3_and_quiesces_after_final_decision(self):
        source = self.orchestrator.read_text(encoding="utf-8")
        for token in (
            "M3TrialOrchestrator", "p450_D435i_mid360_0",
            "m5_step2_aerial_source.launch",
            "m5_step2_ground_downstream.launch",
            '"/m5/aerial_traversability"', '"/m5/status"',
            "_wait_m5_pair_after_obstacle", "_run_downstream",
            "_quiesce_source_after_decision", "ARRIVED",
            '"/m5/internal_approach_status"',
            '"/m5/aerial_source_quiesced"',
            "_abort_and_land_p450", "quiesce_aerial_sensors",
            'self._stop_child("source")',
        ):
            self.assertIn(token, source)
        for forbidden in (
            'Publisher("/ground_pick/known_brick_pose"',
            'Publisher("/m3/raw_aerial_coarse"',
            "SetModelState",
        ):
            self.assertNotIn(forbidden, source)

        handoff = source.split(
            "def _land_source_for_ground_handoff", 1)[1].split(
                "def _quiesce_source_after_decision", 1)[0]
        self.assertLess(handoff.index("quiesce_aerial_sensors()"),
                        handoff.index('self._stop_child("source")'))

    def test_staged_obstacle_refreshes_and_audits_independent_ground_costmap(self):
        source = self.orchestrator.read_text(encoding="utf-8")
        run = source.split("def _run_aerial_source", 1)[1].split(
            "def _land_and_stop_source", 1)[0]
        self.assertLess(run.index("_spawn_traversal_obstacle()"),
                        run.index('"source", "m5_step2_aerial_source.launch"'))
        self.assertLess(run.index("_audit_ground_costmap_after_spawn()"),
                        run.index('"source", "m5_step2_aerial_source.launch"'))
        self.assertLess(run.index("_spawn_traversal_obstacle()"),
                        run.index("_refresh_ground_costmap_after_spawn()"))
        self.assertLess(run.index("_refresh_ground_costmap_after_spawn()"),
                        run.index("_audit_ground_costmap_after_spawn()"))
        self.assertLess(run.index("_audit_ground_costmap_after_spawn()"),
                        run.index("_publish_coarse_once()"))
        self.assertLess(run.index('"source", "m5_step2_aerial_source.launch"'),
                        run.index("_wait_m5_pair_after_obstacle()"))
        self.assertNotIn("_wait_traversal_costmap()", run)
        refresh = source.split(
            "def _refresh_ground_costmap_after_spawn", 1)[1].split(
                "def _audit_ground_costmap_after_spawn", 1)[0]
        for token in (
            '"/move_base/clear_costmaps"', "self.clear_costmaps()",
            '"clear_costmaps_called"',
        ):
            self.assertIn(token, refresh)
        audit = source.split(
            "def _audit_ground_costmap_after_spawn", 1)[1].split(
                "def _run_aerial_source", 1)[0]
        for token in (
            "ground_costmap_update_after_spawn", "_costmap_contains_obstacle",
            '"costmap_updated_after_spawn"', '"costmap_observed"',
            '"INDEPENDENT_FINAL_SAFETY_GATE"',
        ):
            self.assertIn(token, audit)

    def test_renderer_expands_only_the_startup_audit_envelope_for_fixed_scene(self):
        source = self.renderer.read_text(encoding="utf-8")
        for token in (
            "_bind_m5_preflight_envelope", "approach_distance_max",
            "m5_preflight_approach_distance_max",
        ):
            self.assertIn(token, source)
        config = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        corridor = next(item for item in config["scenarios"]
                        if item["id"] == "corridor")
        self.assertEqual([2.20, 0.00, 0.0265, 0.00],
                         corridor["brick_pose"])
        self.assertEqual([0.0, 0.0, 0.36, 0.0], corridor["bunker_pose"])

    def test_monitor_and_manifest_enforce_evidence_and_zero_action_reject(self):
        monitor = self.monitor.read_text(encoding="utf-8")
        manifest = self.manifest.read_text(encoding="utf-8")
        for token in (
            "/m5/aerial_traversability", "/m5/status",
            "matched_pair_stamps_ns", "candidate_aerial_evidence",
            "occupied_bounds", "occupied_centroid", "queue_size=512",
        ):
            self.assertIn(token, monitor)
        for token in (
            "AERIAL_OCCUPIED", "base_score", "aerial_adjustment",
            "final_score", "move_base_goal_count", "arm_goal_count",
            "brick_lift", "0.10", "source_key_consistent",
            "artifact_sha256", "ground_source_sha256",
            "downstream_source_hash", "costmap_updated_after_spawn",
            "clear_costmaps_called", "pair_key_exact", "status_stamp_ns",
        ):
            self.assertIn(token, manifest)
        self.assertIn("DOWNSTREAM_SOURCE_HASH", self.single.read_text(
            encoding="utf-8"))

    def test_runner_has_no_matrix_escape_hatches_and_binds_frozen_ground(self):
        single = self.single.read_text(encoding="utf-8")
        runner = self.runner.read_text(encoding="utf-8")
        for token in (GROUND_AUTHORITY, GROUND_OVERLAY,
                      "verify_m32_overlay.py", "m5_step2_trial.launch",
                      "package_source_sha256"):
            self.assertIn(token, single)
        self.assertIn(
            "roslaunch --files task_aware_approach "
            "m5_step2_ground_downstream.launch", single)
        self.assertIn("EXPECTED_SCENARIOS", runner)
        for forbidden in ("--limit", "--skip"):
            self.assertNotIn(forbidden, runner)

    def test_renderer_binds_world_and_corridor_physical_geometry(self):
        source = self.renderer.read_text(encoding="utf-8")
        for token in (
            "load_paper_scenario", "canonical_paper_scenario_hash",
            "p450_D435i_mid360_0", "corridor", "collision",
            "world.sdf", "traversal-obstacle.sdf",
            "_fully_blocked_sdf", "positive_side_buttress",
        ):
            self.assertIn(token, source)


if __name__ == "__main__":
    unittest.main()
