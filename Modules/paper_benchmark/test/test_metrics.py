#!/usr/bin/env python3
import unittest

from paper_benchmark.metrics import empty_metrics, normalize_task_aware


class MetricsTest(unittest.TestCase):
    def test_empty_metrics_use_null_not_fake_zero(self):
        metrics = empty_metrics()
        self.assertIsNone(metrics["perception"]["coarse_pose_error"])
        self.assertIsNone(metrics["navigation"]["path_length"])
        self.assertIsNone(metrics["manipulation"]["lift_height"])
        self.assertIsNone(metrics["end_to_end"]["failure_stage"])

    def test_success_is_normalized_with_path_and_phase_duration(self):
        raw = {
            "initial_detection_success": True,
            "coarse_pose_error": {"xy": 0.01, "z": 0.002,
                                  "position": 0.0102, "yaw": 0.03},
            "coarse_perception_time": 8.0,
            "approach_success": True,
            "approach_selection_time": 0.7,
            "approach_status": {"candidate_count": 9,
                                "safe_candidate_count": 3},
            "navigation_success": True,
            "navigation_error": {"xy": 0.02, "yaw": 0.01},
            "navigation_trace": [
                {"pose": [0.0, 0.0, 0.0]},
                {"pose": [0.3, 0.4, 0.1]},
                {"pose": [0.6, 0.8, 0.2]},
            ],
            "phase_history": [
                {"state": "COARSE_RELEASED", "wall_elapsed": 10.0},
                {"state": "M5_SOURCE_QUIESCED", "wall_elapsed": 14.5},
            ],
            "refine_success": True,
            "ground_refine_pose_error": {"xy": 0.004, "z": 0.001,
                                         "position": 0.0042, "yaw": 0.02},
            "planning_success": True,
            "grasp_success": True,
            "brick_lift": 0.14,
            "end_to_end_success": True,
            "total_task_time": 40.0,
            "failure_stage": "",
            "p450_flight_time": 7.0,
            "p450_flight_distance": 4.0,
            "aerial_map": {"coverage": 0.8, "free_ratio": 0.7,
                           "occupied_ratio": 0.1, "unknown_ratio": 0.2},
        }
        result = normalize_task_aware(
            raw, {"passed": True}, {"complete": True})
        self.assertEqual(result["trial_status"], "SUCCESS")
        self.assertAlmostEqual(result["navigation"]["path_length"], 1.0)
        self.assertAlmostEqual(result["navigation"]["time"], 4.5)
        self.assertAlmostEqual(
            result["navigation"]["approach_selection_time"], 0.7)
        self.assertEqual(result["navigation"]["candidate_count"], 9)
        self.assertEqual(result["navigation"]["feasible_candidate_count"], 3)
        self.assertEqual(result["perception"]["aerial_map"]["free_ratio"], 0.7)
        self.assertEqual(result["manipulation"]["lift_height"], 0.14)
        self.assertTrue(result["end_to_end"]["retrieval_success"])

    def test_no_feasible_approach_is_classified(self):
        raw = {
            "initial_detection_success": True,
            "approach_success": False,
            "navigation_success": False,
            "refine_success": False,
            "planning_success": False,
            "grasp_success": False,
            "end_to_end_success": False,
            "failure_stage": "navigation_failed",
            "approach_status": {"state": "REJECTED",
                                "reason": "NO_TASK_FEASIBLE_CANDIDATE"},
        }
        result = normalize_task_aware(
            raw, {"passed": True}, {"complete": True})
        self.assertEqual(result["trial_status"], "TASK_FAILED")
        self.assertEqual(result["end_to_end"]["failure_stage"],
                         "NO_FEASIBLE_APPROACH")

    def test_refine_planning_grasp_and_lift_failures_map_in_order(self):
        cases = (
            ({"refine_success": False}, "REFINE_FAILED"),
            ({"refine_success": True, "planning_success": False},
             "PLANNING_FAILED"),
            ({"refine_success": True, "planning_success": True,
              "grasp_success": False}, "GRASP_FAILED"),
            ({"refine_success": True, "planning_success": True,
              "grasp_success": True, "brick_lift": 0.05}, "LIFT_FAILED"),
        )
        for fields, expected in cases:
            raw = {
                "initial_detection_success": True,
                "approach_success": True,
                "navigation_success": True,
                "end_to_end_success": False,
                **fields,
            }
            result = normalize_task_aware(
                raw, {"passed": False}, {"complete": True})
            self.assertEqual(result["end_to_end"]["failure_stage"], expected)

    def test_infrastructure_failure_is_not_scientific_failure(self):
        result = normalize_task_aware(
            {"initial_detection_success": False,
             "failure_stage": "infrastructure"},
            {"passed": False},
            {"complete": False, "reason": "ROS_MASTER_TIMEOUT"})
        self.assertEqual(result["trial_status"], "INFRASTRUCTURE_FAILED")
        self.assertIsNone(result["end_to_end"]["failure_stage"])
        self.assertEqual(result["infrastructure"]["failure_reason"],
                         "ROS_MASTER_TIMEOUT")


if __name__ == "__main__":
    unittest.main()
