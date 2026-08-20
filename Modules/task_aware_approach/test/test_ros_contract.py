#!/usr/bin/env python3
from pathlib import Path
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]
GROUND_BASELINE = "f452de316a11abd9259ce1139b37d7edc1625e31"


class RosNodeContractTest(unittest.TestCase):
    def setUp(self):
        self.node = ROOT / "scripts" / "task_aware_approach_node.py"
        self.relay = ROOT / "scripts" / "restamped_source_key_relay_node.py"
        self.config = ROOT / "config" / "task_aware_approach.yaml"
        self.m5_config = ROOT / "config" / "m5_task_aware.yaml"

    def test_node_reuses_frozen_navigation_safety_and_pairs_exact_quality_key(self):
        self.assertTrue(self.node.is_file(), "missing ROS node")
        source = self.node.read_text(encoding="utf-8")
        for token in (
            "parse_quality",
            "MeasurementKey(",
            "quality.key.secs",
            "quality.key.nsecs",
            "quality.key.seq",
            'payload["position_spread"]',
            'payload["yaw_spread"]',
            "candidate_bearing_is_supported(",
            "candidate_is_clear(",
            "costmap_is_ready(",
            "path_sweep_avoids_target(",
            "GetPlanRequest(",
            "plan_call_timeout",
            "queue.Empty",
            "validate_costmap_metadata(",
            "validate_snapshot_time(",
            "validate_plan_geometry(",
            "interpolate_plan_path(",
            "validate_planar_transform(",
            "getLatestCommonTime(",
            "_fresh_costmap(",
            "selected_revalidation",
            "revalidation_pose = self._robot_pose()",
            "SimpleActionClient(self.move_base_action",
        ):
            self.assertIn(token, source)

    def test_node_has_wire_compatible_outputs_and_no_manipulation_side_channel(self):
        self.assertTrue(self.node.is_file(), "missing ROS node")
        source = self.node.read_text(encoding="utf-8")
        for topic in (
            "/m4/keyed_approach_known_brick_pose",
            "/ground_pick/aerial_perception_quality",
            "/bunker/approach_pose",
            "/bunker/approach_status",
            "/m4/task_feasibility",
            "/m4/candidate_markers",
        ):
            self.assertIn(topic, source)
        for state in (
            "DUPLICATE_IGNORED", "NO_TASK_FEASIBLE_CANDIDATE",
            "APPROACH_GENERATED", "NAVIGATING", "ARRIVED",
            "NAVIGATION_FAILED",
        ):
            self.assertIn(state, source)
        for forbidden in (
            'Publisher("/brick_pose"',
            "arm_controller/follow_joint_trajectory",
            "gripper_controller",
            "SetModelState",
        ):
            self.assertNotIn(forbidden, source)

    def test_config_is_explicit_conservative_and_bound_to_ground_evidence(self):
        self.assertTrue(self.config.is_file(), "missing M4 config")
        config = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        self.assertEqual("odom", config["target_frame"])
        self.assertEqual("base_link", config["robot_frame"])
        self.assertEqual(8, config["radial_count"])
        self.assertEqual(0.67, config["work_distance"])
        self.assertEqual([0.15, 0.0], config["arm_offset"])
        self.assertEqual([0.64, 0.88], config["manipulation_reach"])
        self.assertEqual(0.12, config["manipulation_lateral_limit"])
        self.assertEqual([0.75, 0.86], config["refine_forward_bounds"])
        self.assertEqual(0.09, config["refine_lateral_limit"])
        self.assertEqual(
            {"path": 0.45, "initial_turn": 0.15,
             "manipulation": 0.25, "observability": 0.15},
            config["score_weights"],
        )
        self.assertEqual(GROUND_BASELINE, config["ground_baseline_commit"])
        self.assertLessEqual(
            config["plan_endpoint_position_tolerance"],
            config["plan_tolerance"])
        self.assertIn("brick_pose_robustness.yaml", config["refine_envelope_source"])
        for key in (
            "input_wait_timeout", "navigation_timeout", "tf_timeout",
            "costmap_max_age", "costmap_settle_duration",
            "quality_cache_timeout", "max_position_spread",
            "max_yaw_spread",
            "future_tolerance", "transform_max_age",
            "plan_call_timeout", "plan_endpoint_position_tolerance",
            "plan_endpoint_yaw_tolerance",
        ):
            self.assertGreater(float(config[key]), 0.0)

    def test_package_declares_bridge_parser_as_direct_dependency(self):
        package = (ROOT / "package.xml").read_text(encoding="utf-8")
        cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("<depend>aerial_ground_bridge</depend>", package)
        self.assertIn("aerial_ground_bridge", cmake)

    def test_overlay_relay_restores_original_key_only_after_ground_handshake(self):
        self.assertTrue(self.relay.is_file(), "missing source-key relay")
        source = self.relay.read_text(encoding="utf-8")
        for token in (
            '"/m3/coarse_pose"',
            '"/m2/approach_known_brick_pose"',
            '"/m4/keyed_approach_known_brick_pose"',
            "validate_restamped_pair(",
            "output.header = copy.deepcopy(source.header)",
            "RESTORED",
            "PAIR_TIMEOUT",
        ):
            self.assertIn(token, source)

    def test_unselected_quality_cannot_publish_ground_failure_lifecycle(self):
        source = self.node.read_text(encoding="utf-8")
        quality = source.split("def _quality_cb", 1)[1].split(
            "\n    def ", 1)[0]
        expiry = source.split("def _expiry_cb", 1)[1].split(
            "\n    def ", 1)[0]
        self.assertIn("_publish_input_diagnostic", quality)
        self.assertNotIn('_publish_status("REJECTED", "INVALID_QUALITY"',
                         quality)
        self.assertIn("UNMATCHED_QUALITY_EXPIRED", expiry)
        self.assertIn("_publish_input_diagnostic", expiry)

    def test_m5_mode_exact_pairs_map_status_and_fails_closed(self):
        source = self.node.read_text(encoding="utf-8")
        for token in (
            '"~decision_mode"',
            '"m5_task_aware"',
            '"/m5/aerial_traversability"',
            '"/m5/status"',
            "ExactAerialPairCache",
            "AerialGridMessage(",
            "validate_snapshot(",
            "message.header.stamp.to_nsec()",
            "int(round(payload[\"source_stamp\"] * 1000000000))",
            "_brick_task_center_at_measurement(",
            "_aerial_plan_transform(",
            "AerialEvidenceEvaluator(",
            "require_aerial=self.m5_task_aware",
            "AERIAL_MAP_MISSING",
            "AERIAL_TF_MISSING",
        ):
            self.assertIn(token, source)
        evaluator = (ROOT / "src" / "task_aware_approach" /
                     "aerial_evidence.py").read_text(encoding="utf-8")
        self.assertIn("AERIAL_TASK_CENTER_MISMATCH", evaluator)

    def test_m5_aerial_evidence_is_after_ground_path_and_revalidated(self):
        source = self.node.read_text(encoding="utf-8")
        candidate = source.split("def _candidate_evidence", 1)[1].split(
            "\n    @staticmethod", 1)[0]
        self.assertLess(candidate.index("_path_footprint_is_clear("),
                        candidate.index("_evaluate_aerial_path("))
        self.assertLess(candidate.index("path_sweep_avoids_target("),
                        candidate.index("_evaluate_aerial_path("))
        process = source.split("def _process", 1)[1].split(
            "\n    def _shutdown", 1)[0]
        self.assertIn("selected_revalidation", process)
        self.assertGreaterEqual(process.count("_candidate_evidence("), 2)
        self.assertLess(process.index("selected_revalidation"),
                        process.index("self.output.publish(approach)"))

    def test_m5_overlay_config_does_not_redefine_frozen_m4_weights(self):
        config = yaml.safe_load(self.m5_config.read_text(encoding="utf-8"))
        self.assertEqual("m5_task_aware", config["decision_mode"])
        self.assertEqual("world", config["aerial_frame"])
        self.assertEqual("/m5/aerial_traversability", config["aerial_map_topic"])
        self.assertEqual("/m5/status", config["aerial_status_topic"])
        self.assertEqual(0.05, config["aerial_free_reward"])
        self.assertEqual(0.10, config["aerial_unknown_penalty"])
        self.assertNotIn("score_weights", config)
        self.assertNotIn("footprint", config)


if __name__ == "__main__":
    unittest.main()
