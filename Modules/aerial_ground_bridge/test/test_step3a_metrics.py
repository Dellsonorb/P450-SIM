#!/usr/bin/env python3

import math
import unittest

from aerial_ground_bridge.step3a_metrics import (
    ManipulationProgress,
    planar_pose_error,
    static_base_safe,
    step3a_acceptance_passed,
)


def passing_result():
    return {
        "rgb_frames": 3,
        "depth_frames": 3,
        "camera_info_valid": True,
        "observation_reached": True,
        "controllers_ready": True,
        "official_pose_count": 1,
        "official_pose_frame": "aubo_i5_base_link",
        "official_pose_valid": True,
        "refine_success": True,
        "planning_success": True,
        "grasp_success": True,
        "manipulation_success": True,
        "physical_lift_success": True,
        "lift_distance": 0.14,
        "static_base_safe": True,
        "forbidden_nodes": [],
    }


class Step3AMetricsTest(unittest.TestCase):
    def test_pose_error_wraps_yaw(self):
        error = planar_pose_error(
            (1.0, 2.0, math.pi - 0.01),
            (1.03, 1.96, -math.pi + 0.01),
        )
        self.assertAlmostEqual(0.05, error["xy"])
        self.assertAlmostEqual(0.02, error["yaw"])

    def test_static_base_requires_pose_and_twist_thresholds(self):
        self.assertTrue(static_base_safe(
            (0.0, 0.0, 0.0), (0.001, -0.001, 0.002),
            0.005, 0.01, 0.005, 0.01, 0.01, 0.02))
        self.assertFalse(static_base_safe(
            (0.0, 0.0, 0.0), (0.02, 0.0, 0.0),
            0.005, 0.01, 0.005, 0.01, 0.01, 0.02))
        self.assertFalse(static_base_safe(
            (0.0, 0.0, 0.0), (0.001, 0.0, 0.0),
            0.011, 0.0, 0.005, 0.01, 0.01, 0.02))

    def test_progress_requires_refine_plan_grasp_and_lift(self):
        progress = ManipulationProgress()
        for event in (
                "POSE_PUBLISHED", "PLAN_EXECUTING",
                "BRICK_ATTACHED", "PICK_SUCCESS"):
            progress.observe(event)
        self.assertEqual({
            "refine_success": True,
            "planning_success": True,
            "grasp_success": True,
            "manipulation_success": True,
        }, progress.as_dict())

    def test_progress_ignores_unrelated_events(self):
        progress = ManipulationProgress()
        progress.observe("WAITING")
        self.assertEqual({
            "refine_success": False,
            "planning_success": False,
            "grasp_success": False,
            "manipulation_success": False,
        }, progress.as_dict())

    def test_acceptance_requires_every_boolean_condition(self):
        self.assertTrue(step3a_acceptance_passed(passing_result(), 0.10))
        for key in (
                "camera_info_valid", "observation_reached", "controllers_ready",
                "official_pose_valid", "refine_success",
                "planning_success", "grasp_success", "manipulation_success",
                "physical_lift_success", "static_base_safe"):
            broken = passing_result()
            broken[key] = False
            self.assertFalse(step3a_acceptance_passed(broken, 0.10), key)

    def test_acceptance_requires_live_images_single_pose_and_lift(self):
        mutations = (
            ("rgb_frames", 0),
            ("depth_frames", 0),
            ("official_pose_count", 0),
            ("official_pose_count", 2),
            ("official_pose_frame", "world"),
            ("lift_distance", 0.099),
            ("forbidden_nodes", ["/move_base"]),
        )
        for key, value in mutations:
            broken = passing_result()
            broken[key] = value
            self.assertFalse(step3a_acceptance_passed(broken, 0.10),
                             "{}={!r}".format(key, value))


if __name__ == "__main__":
    unittest.main()
