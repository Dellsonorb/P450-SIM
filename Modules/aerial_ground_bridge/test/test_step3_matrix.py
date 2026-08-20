#!/usr/bin/env python3

import copy
import unittest

from aerial_ground_bridge.step3_matrix import summarize_matrix


def passing_trial(index):
    return {
        "scenario_id": "matrix_{:02d}".format(index),
        "exit_code": 0,
        "manifest": {"acceptance_passed": True},
        "result": {
            "success": True,
            "terminal_state": "SUCCESS",
            "failure": "",
            "m1_pose": {"frame_id": "world"},
            "m1_quality": {"state": "VALID"},
            "aerial_rgb_frames": 10,
            "aerial_depth_frames": 10,
            "bridge_status": {"state": "PUBLISHED"},
            "source_keys_match": True,
            "measurement_stamp_preserved": True,
            "approach_history": ["READY", "NAVIGATING", "ARRIVED"],
            "navigation_error": {"xy": 0.01 + index * 0.001,
                                 "yaw": 0.02},
            "stable_stop": True,
            "refine_success": True,
            "ground_point_count": 100,
            "ground_refine_pose_error": {
                "position": 0.002, "xy": 0.0015,
                "z": 0.0002, "yaw": 0.01},
            "aerial_pose_error": {
                "position": 0.01, "xy": 0.008,
                "z": 0.004, "yaw": 0.03},
            "planning_success": True,
            "grasp_success": True,
            "physical_lift_success": True,
            "lift_distance": 0.12,
            "p450_landed": True,
            "task_duration": 60.0 + index,
        },
    }


class Step3MatrixTest(unittest.TestCase):
    def test_five_complete_trials_produce_stage_rates_and_error_stats(self):
        summary = summarize_matrix(
            [passing_trial(index) for index in range(5)], expected_count=5)
        self.assertTrue(summary["acceptance_passed"])
        self.assertEqual(5, summary["trial_count"])
        self.assertEqual(1.0, summary["end_to_end_success_rate"])
        for stage in ("aerial_perception", "bridge", "navigation",
                      "refine", "planning", "grasp", "lift", "landing"):
            self.assertEqual(1.0, summary["stage_success_rates"][stage])
        self.assertEqual(0.012, summary["errors"]["navigation_xy"]["mean"])
        self.assertEqual(
            "matrix_04", summary["worst_cases"]["navigation_xy"])
        self.assertEqual({}, summary["failure_types"])

    def test_any_failed_stage_is_classified_and_fails_acceptance(self):
        trials = [passing_trial(index) for index in range(5)]
        failed = copy.deepcopy(trials[-1])
        failed["exit_code"] = 1
        failed["manifest"] = None
        failed["result"]["success"] = False
        failed["result"]["terminal_state"] = "FAILED"
        failed["result"]["failure"] = "PICKING:[ERROR] AG95 close failed"
        failed["result"]["grasp_success"] = False
        failed["result"]["physical_lift_success"] = False
        failed["result"]["p450_landed"] = True
        trials[-1] = failed
        summary = summarize_matrix(trials, expected_count=5)
        self.assertFalse(summary["acceptance_passed"])
        self.assertEqual(0.8, summary["end_to_end_success_rate"])
        self.assertEqual(0.8, summary["stage_success_rates"]["grasp"])
        self.assertEqual(
            1, summary["failure_types"]["PICKING:AG95_CLOSE_FAILED"])

    def test_matrix_size_and_unique_ids_are_fail_closed(self):
        with self.assertRaises(ValueError):
            summarize_matrix([passing_trial(index) for index in range(3)], 3)
        duplicated = [passing_trial(index) for index in range(5)]
        duplicated[-1]["scenario_id"] = duplicated[0]["scenario_id"]
        with self.assertRaises(ValueError):
            summarize_matrix(duplicated, 5)


if __name__ == "__main__":
    unittest.main()
