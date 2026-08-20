#!/usr/bin/env python3

import copy
import unittest

from aerial_ground_bridge.step3_metrics import step3_acceptance_passed


def passing_result():
    return {
        "terminal_state": "SUCCESS",
        "failure": "",
        "state_history": [
            "WAIT_RUNTIME", "AERIAL_ACQUIRE", "NAVIGATING",
            "STABLE_STOP", "REFINING", "MANIPULATION_HANDOFF",
            "PICKING", "LANDING", "SUCCESS",
        ],
        "source_keys_match": True,
        "measurement_stamp_preserved": True,
        "tf_position_error": 0.0,
        "tf_yaw_error": 0.0,
        "relay_forwarded_count": 1,
        "relay_ignored_count": 2,
        "preflight_history": [
            "WAITING_FOR_SYSTEM", "MISSION_STARTED", "SAMPLING_RELEASED"],
        "approach_history": [
            "READY", "APPROACH_GENERATED", "NAVIGATING", "ARRIVED"],
        "navigation_error": {"xy": 0.02, "yaw": 0.01},
        "stable_stop": True,
        "stable_stop_duration": 1.05,
        "navigation_joint_max_abs": 0.002,
        "p450_ground_clearance_xy": 2.18,
        "p450_ground_minimum_clearance": 1.80,
        "aerial_rgb_frames": 40,
        "aerial_depth_frames": 40,
        "ground_rgb_frames": 100,
        "ground_depth_frames": 100,
        "ground_camera_info_valid": True,
        "ground_point_count": 1000,
        "observation_reached": True,
        "controller_handoff_history": [
            "WAITING", "STOPPING_CONTROLLERS", "PREPOSITION_OBSERVATION",
            "OBSERVATION_READY", "DELETE_NAVIGATION_MODEL",
            "SPAWN_FIXED_MODEL", "PREPOSITION_MANIPULATION",
            "STARTING_CONTROLLERS", "EXECUTE_OBSERVATION_TRAJECTORY",
            "MANIPULATION_READY"],
        "controller_handoff_status": {"state": "MANIPULATION_READY"},
        "controllers_ready": True,
        "official_pose_count": 1,
        "official_pose_valid": True,
        "refine_pose_is_new": True,
        "refine_success": True,
        "planning_success": True,
        "grasp_success": True,
        "manipulation_success": True,
        "physical_lift_success": True,
        "lift_distance": 0.12,
        "bunker_manipulation_drift": {"xy": 0.001, "yaw": 0.002},
        "final_models": {
            "bunker": {"linear_speed": 0.001, "angular_speed": 0.002},
        },
        "final_command": [0.0, 0.0],
        "final_odom_twist": [0.0, 0.0],
        "p450_ever_armed": True,
        "p450_final_armed": False,
        "p450_landed": True,
        "land_command_count": 3,
    }


class Step3MetricsTest(unittest.TestCase):
    def assert_rejected(self, field, value):
        result = passing_result()
        result[field] = value
        self.assertFalse(step3_acceptance_passed(result, minimum_lift=0.10),
                         "{}={!r}".format(field, value))

    def test_complete_result_passes_only_with_every_stage(self):
        self.assertTrue(step3_acceptance_passed(
            passing_result(), minimum_lift=0.10))
        for field, value in (
                ("terminal_state", "LANDING"),
                ("failure", "PICKING:TIMEOUT"),
                ("source_keys_match", False),
                ("measurement_stamp_preserved", False),
                ("tf_position_error", 0.001),
                ("relay_forwarded_count", 2),
                ("relay_ignored_count", 0),
                ("stable_stop", False),
                ("navigation_joint_max_abs", 0.051),
                ("p450_ground_clearance_xy", 1.79),
                ("p450_ground_minimum_clearance", 1.79),
                ("aerial_rgb_frames", 0),
                ("ground_depth_frames", 0),
                ("ground_camera_info_valid", False),
                ("observation_reached", False),
                ("controller_handoff_history", ["WAITING", "FAILED"]),
                ("controller_handoff_status", {"state": "FAILED"}),
                ("official_pose_count", 2),
                ("refine_pose_is_new", False),
                ("planning_success", False),
                ("grasp_success", False),
                ("manipulation_success", False),
                ("lift_distance", 0.099),
                ("p450_final_armed", True),
                ("p450_landed", False),
                ("land_command_count", 1)):
            with self.subTest(field=field):
                self.assert_rejected(field, value)

    def test_navigation_stop_and_manipulation_drift_use_frozen_limits(self):
        for path, value in (
                (("navigation_error", "xy"), 0.081),
                (("navigation_error", "yaw"), 0.081),
                (("bunker_manipulation_drift", "xy"), 0.0051),
                (("bunker_manipulation_drift", "yaw"), 0.0101),
                (("final_models", "bunker", "linear_speed"), 0.0101),
                (("final_models", "bunker", "angular_speed"), 0.0201)):
            result = passing_result()
            target = result
            for key in path[:-1]:
                target = target[key]
            target[path[-1]] = value
            with self.subTest(path=path):
                self.assertFalse(step3_acceptance_passed(
                    result, minimum_lift=0.10))

    def test_required_state_histories_cannot_be_reordered_or_skipped(self):
        result = passing_result()
        result["state_history"] = result["state_history"][:-2] + ["SUCCESS"]
        self.assertFalse(step3_acceptance_passed(result, 0.10))
        result = passing_result()
        result["approach_history"].remove("NAVIGATING")
        self.assertFalse(step3_acceptance_passed(result, 0.10))
        result = passing_result()
        result["preflight_history"].remove("SAMPLING_RELEASED")
        self.assertFalse(step3_acceptance_passed(result, 0.10))


if __name__ == "__main__":
    unittest.main()
