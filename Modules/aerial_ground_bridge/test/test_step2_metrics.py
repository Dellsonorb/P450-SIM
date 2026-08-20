#!/usr/bin/env python3

import math
import unittest

from aerial_ground_bridge.step2_metrics import (
    StopWindow,
    acceptance_passed,
    pose_error,
    transform_planar_pose,
)


class Step2MetricsTest(unittest.TestCase):
    def test_pose_error_wraps_yaw(self):
        error = pose_error((1.03, 1.96, -math.pi + 0.02),
                           (1.00, 2.00, math.pi - 0.01))
        self.assertAlmostEqual(0.05, error["xy"], places=8)
        self.assertAlmostEqual(0.03, error["yaw"], places=8)

    def test_planar_transform_matches_nonidentity_reference(self):
        output = transform_planar_pose(
            (1.0, 2.0, 0.03, 0.4),
            (0.5, -0.25, -0.05),
            0.3,
        )
        self.assertAlmostEqual(0.8642960758, output[0], places=8)
        self.assertAlmostEqual(1.9561931849, output[1], places=8)
        self.assertAlmostEqual(-0.02, output[2], places=8)
        self.assertAlmostEqual(0.7, output[3], places=8)

    def test_stop_window_requires_continuous_fresh_command_and_odometry(self):
        window = StopWindow(1.0, 0.01, 0.02, 0.60)
        self.assertFalse(window.observe(0.0, 0.0, 0.0, 0.0, True, True))
        self.assertFalse(window.observe(0.5, 0.0, 0.0, 0.0, True, True))
        self.assertTrue(window.observe(1.0, 0.0, 0.0, 0.0, True, True))
        self.assertAlmostEqual(1.0, window.achieved_duration)
        self.assertFalse(window.observe(1.1, 0.02, 0.0, 0.0, True, True))
        self.assertEqual(0.0, window.achieved_duration)

    def test_stop_window_resets_on_stale_input_or_sample_gap(self):
        window = StopWindow(1.0, 0.01, 0.02, 0.15)
        window.observe(0.0, 0.0, 0.0, 0.0, True, True)
        self.assertFalse(window.observe(0.1, 0.0, 0.0, 0.0, False, True))
        window.observe(1.0, 0.0, 0.0, 0.0, True, True)
        self.assertFalse(window.observe(1.3, 0.0, 0.0, 0.0, True, True))
        self.assertEqual(0.0, window.achieved_duration)

    def valid_result(self):
        return {
            "rgb_frames": 10,
            "depth_frames": 10,
            "source_keys_match": True,
            "measurement_stamp_preserved": True,
            "armed_before_measurement": True,
            "tf_position_error": 0.0,
            "tf_yaw_error": 0.0,
            "relay_forwarded_count": 1,
            "relay_ignored_count": 3,
            "approach_status_history": [
                "READY", "APPROACH_GENERATED", "NAVIGATING", "ARRIVED"],
            "goal_xy_error": 0.03,
            "goal_yaw_error": 0.02,
            "stable_stop": True,
            "stable_stop_duration": 1.1,
            "forbidden_nodes": [],
            "preflight_state": "SAMPLING_RELEASED",
        }

    def test_acceptance_requires_each_safety_and_evidence_condition(self):
        result = self.valid_result()
        self.assertTrue(acceptance_passed(result, 0.08, 0.08, 1e-5, 1.0))
        failures = {
            "rgb_frames": 0,
            "source_keys_match": False,
            "measurement_stamp_preserved": False,
            "armed_before_measurement": False,
            "tf_position_error": 0.1,
            "relay_forwarded_count": 2,
            "relay_ignored_count": 0,
            "goal_xy_error": 0.2,
            "stable_stop": False,
            "forbidden_nodes": ["/move_group"],
            "preflight_state": "PREFLIGHT_FAILED",
        }
        for field, value in failures.items():
            case = self.valid_result()
            case[field] = value
            with self.subTest(field=field):
                self.assertFalse(acceptance_passed(
                    case, 0.08, 0.08, 1e-5, 1.0))


if __name__ == "__main__":
    unittest.main()
