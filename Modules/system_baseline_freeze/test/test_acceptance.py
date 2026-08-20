#!/usr/bin/env python3
import copy
import unittest

from system_baseline_freeze.acceptance import safe_rejection_checks


def valid_result():
    return {
        "end_to_end_success": False,
        "navigation_success": False,
        "refine_success": False,
        "planning_success": False,
        "grasp_success": False,
        "approach_pose": None,
        "refined_pose": None,
        "official_pose": None,
        "final_cmd_vel": [0.0, 0.0],
        "final_odom_twist": [0.0001, -0.0002],
        "navigation_trace": [{
            "raw_command": [0.0, 0.0],
            "gated_command": [0.0, 0.0],
        }],
        "ground_task_status": {
            "state": "FAILED",
            "failure_detail": "NO_TASK_FEASIBLE_CANDIDATE",
            "pick_started": False,
            "fresh_pose_after_stop": False,
            "planning_success": False,
            "grasp_success": False,
        },
    }


def valid_m4_audit():
    return {
        "terminal_feasibility": {
            "state": "REJECTED",
            "reason": "NO_TASK_FEASIBLE_CANDIDATE",
            "selected_candidate": None,
        },
        "move_base_goal_count": 0,
        "move_base_goals": [],
        "arm_goals": [{"goal_id": "/baseline_startup_stow-2-17.027"}],
    }


class SafeRejectionAcceptanceTest(unittest.TestCase):
    def test_complete_safe_rejection_contract_passes(self):
        checks = safe_rejection_checks(valid_result(), valid_m4_audit())
        self.assertTrue(checks)
        self.assertTrue(all(checks.values()), checks)

    def test_started_navigation_or_manipulation_is_rejected(self):
        result = valid_result()
        audit = valid_m4_audit()
        audit["move_base_goal_count"] = 1
        audit["move_base_goals"] = [{"goal_id": "move_base-1"}]
        result["ground_task_status"]["pick_started"] = True
        checks = safe_rejection_checks(result, audit)
        self.assertFalse(checks["no_navigation_goal"])
        self.assertFalse(checks["no_ground_manipulation"])

    def test_pose_or_nonzero_command_is_rejected(self):
        result = valid_result()
        result["approach_pose"] = {"frame_id": "odom"}
        result["navigation_trace"][0]["gated_command"] = [0.01, 0.0]
        checks = safe_rejection_checks(result, valid_m4_audit())
        self.assertFalse(checks["no_downstream_pose"])
        self.assertFalse(checks["zero_navigation_command_trace"])

    def test_terminal_motion_or_non_startup_arm_goal_is_rejected(self):
        result = valid_result()
        audit = valid_m4_audit()
        result["final_odom_twist"] = [0.02, 0.0]
        audit["arm_goals"].append({"goal_id": "/brick_pick-3-44.0"})
        checks = safe_rejection_checks(result, audit)
        self.assertFalse(checks["terminal_zero_speed"])
        self.assertFalse(checks["no_post_decision_arm_goal"])

    def test_wrong_reason_cannot_pass_as_safe_rejection(self):
        audit = copy.deepcopy(valid_m4_audit())
        audit["terminal_feasibility"]["reason"] = "TIMEOUT"
        checks = safe_rejection_checks(valid_result(), audit)
        self.assertFalse(checks["explicit_no_safe_candidate_rejection"])


if __name__ == "__main__":
    unittest.main()
