#!/usr/bin/env python3
import copy
import unittest

from task_aware_approach.m5_step3_acceptance import evaluate_step3


VIEWS = ["north_center", "north_east", "corridor_east"]


def fixture():
    result = {
        "m5_step3": True,
        "infrastructure_complete": True,
        "forwarded_count": 1,
        "coarse_publish_count": 1,
        "navigation_success": True,
        "refine_success": True,
        "planning_success": True,
        "grasp_success": True,
        "end_to_end_success": True,
        "brick_lift": 0.125,
        "viewpoint_sequence_status": {
            "ready": True,
            "viewpoint_ids": list(VIEWS),
            "completed_viewpoints": list(VIEWS),
            "active_viewpoint": VIEWS[-1],
            "generation": 1,
        },
    }
    snapshots = {
        VIEWS[0]: {
            "width": 60, "height": 60, "resolution": 0.1,
            "origin": [-1.2, -3.0], "free_count": 100,
            "occupied_count": 2, "unknown_count": 3498,
            "free_indices": list(range(100)),
            "occupied_indices": [1000, 1001],
            "status": {"mission_generation": 1,
                       "free_without_ground_evidence_count": 0},
        },
        VIEWS[1]: {
            "width": 60, "height": 60, "resolution": 0.1,
            "origin": [-1.2, -3.0], "free_count": 125,
            "occupied_count": 3, "unknown_count": 3472,
            "free_indices": list(range(125)),
            "occupied_indices": [1000, 1001, 1002],
            "status": {"mission_generation": 1,
                       "free_without_ground_evidence_count": 0},
        },
        VIEWS[2]: {
            "width": 60, "height": 60, "resolution": 0.1,
            "origin": [-1.2, -3.0], "free_count": 145,
            "occupied_count": 3, "unknown_count": 3452,
            "free_indices": list(range(145)),
            "occupied_indices": [1000, 1001, 1002],
            "status": {"mission_generation": 1,
                       "free_without_ground_evidence_count": 0},
        },
    }
    candidates = [
        {
            "id": "base_best", "feasible": True,
            "base_score": 0.10, "final_score": 0.20,
            "aerial_adjustment": 0.10,
            "aerial": {"state": "VALID", "hard_reject": False,
                       "free_cell_count": 0, "free_ratio": 0.0,
                       "unknown_ratio": 1.0, "aerial_adjustment": 0.10},
        },
        {
            "id": "observed_free", "feasible": True,
            "base_score": 0.12, "final_score": 0.15,
            "aerial_adjustment": 0.03,
            "aerial": {"state": "VALID", "hard_reject": False,
                       "free_cell_count": 20, "free_ratio": 0.4,
                       "unknown_ratio": 0.5, "aerial_adjustment": 0.03},
        },
    ]
    audit = {
        "view_snapshots": snapshots,
        "terminal_feasibility": {
            "state": "SELECTED",
            "selected_candidate": "observed_free",
            "candidates": candidates,
        },
        "matched_pair_count": 30,
    }
    return result, audit


class M5Step3AcceptanceTest(unittest.TestCase):
    def test_accepts_increased_free_preserved_occupied_and_e2e_lift(self):
        result, audit = fixture()

        decision = evaluate_step3(result, audit, VIEWS)

        self.assertTrue(decision["accepted"])
        self.assertEqual(45, decision["coverage"]["free_gain_cells"])
        self.assertEqual(
            45, decision["coverage"]["first_unknown_to_final_free_cells"])
        self.assertTrue(decision["coverage"]["occupied_preserved"])
        self.assertLess(decision["selected"]["free_reward_component"], 0.0)
        self.assertTrue(decision["ranking"]["changed"])
        self.assertTrue(decision["ranking"]["observed_free_direction"])

    def test_rejects_when_later_free_evidence_erases_occupied_cell(self):
        result, audit = fixture()
        audit["view_snapshots"][VIEWS[-1]]["occupied_indices"] = [1001, 1002]

        decision = evaluate_step3(result, audit, VIEWS)

        self.assertFalse(decision["accepted"])
        self.assertIn("OCCUPIED_EVIDENCE_ERASED", decision["failures"])

    def test_rejects_unknown_only_selected_path_even_if_e2e_fields_are_true(self):
        result, audit = fixture()
        selected = audit["terminal_feasibility"]["candidates"][1]
        selected["aerial"].update({
            "free_cell_count": 0, "free_ratio": 0.0,
            "unknown_ratio": 1.0, "aerial_adjustment": 0.10,
        })
        selected.update({"aerial_adjustment": 0.10, "final_score": 0.22})

        decision = evaluate_step3(result, audit, VIEWS)

        self.assertFalse(decision["accepted"])
        self.assertIn("SELECTED_PATH_HAS_NO_OBSERVED_FREE", decision["failures"])

    def test_rejects_incomplete_or_cross_generation_sequence(self):
        result, audit = fixture()
        result["viewpoint_sequence_status"]["completed_viewpoints"] = VIEWS[:2]
        audit["view_snapshots"][VIEWS[-1]]["status"]["mission_generation"] = 2

        decision = evaluate_step3(result, audit, VIEWS)

        self.assertFalse(decision["accepted"])
        self.assertIn("VIEWPOINT_SEQUENCE_INCOMPLETE", decision["failures"])
        self.assertIn("MISSION_GENERATION_MISMATCH", decision["failures"])

    def test_rejects_any_downstream_or_lift_failure(self):
        for field in (
            "navigation_success", "refine_success", "planning_success",
            "grasp_success", "end_to_end_success",
        ):
            result, audit = fixture()
            result[field] = False
            with self.subTest(field=field):
                decision = evaluate_step3(result, audit, VIEWS)
                self.assertFalse(decision["accepted"])
                self.assertIn(field.upper(), decision["failures"])
        result, audit = fixture()
        result["brick_lift"] = 0.099
        self.assertIn(
            "BRICK_LIFT_BELOW_0_10_M",
            evaluate_step3(result, audit, VIEWS)["failures"],
        )


if __name__ == "__main__":
    unittest.main()
