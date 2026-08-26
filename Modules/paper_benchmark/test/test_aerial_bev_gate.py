#!/usr/bin/env python3
import unittest

from paper_benchmark.aerial_bev_gate import (
    AerialGateError,
    bind_status_to_source_key,
    decide_aerial_gate,
)


class AerialBevGateTest(unittest.TestCase):
    def test_occupied_is_a_non_overridable_hard_reject(self):
        decision = decide_aerial_gate({
            "hard_reject": True,
            "reason": "AERIAL_OCCUPIED",
            "occupied_cell_count": 2,
            "free_cell_count": 100,
            "unknown_cell_count": 0,
            "aerial_adjustment": -0.05,
        })
        self.assertFalse(decision.forward_goal)
        self.assertEqual(decision.reason, "AERIAL_OCCUPIED")
        self.assertEqual(decision.candidate_count, 1)

    def test_clear_forwards_the_same_single_candidate_without_rescoring(self):
        decision = decide_aerial_gate({
            "hard_reject": False,
            "reason": "AERIAL_CLEAR",
            "occupied_cell_count": 0,
            "free_cell_count": 40,
            "unknown_cell_count": 10,
            "aerial_adjustment": -0.03,
        })
        self.assertTrue(decision.forward_goal)
        self.assertEqual(decision.reason, "AERIAL_CLEAR")
        self.assertEqual(decision.candidate_count, 1)
        self.assertFalse(decision.ranking_enabled)

    def test_invalid_or_missing_evidence_fails_closed(self):
        with self.assertRaisesRegex(AerialGateError, "hard_reject"):
            decide_aerial_gate({"reason": "AERIAL_CLEAR"})
        with self.assertRaisesRegex(AerialGateError, "occupied"):
            decide_aerial_gate({
                "hard_reject": False, "reason": "AERIAL_CLEAR",
                "occupied_cell_count": -1, "free_cell_count": 0,
                "unknown_cell_count": 0, "aerial_adjustment": 0.0,
            })

    def test_arrived_status_is_bound_to_the_exact_coarse_source_key(self):
        payload = bind_status_to_source_key(
            {"state": "ARRIVED", "candidate_id": "direct"},
            (12, 34, 56))
        self.assertEqual(payload["measurement_stamp_secs"], 12)
        self.assertEqual(payload["measurement_stamp_nsecs"], 34)
        self.assertEqual(payload["source_seq"], 56)
        with self.assertRaisesRegex(AerialGateError, "source key"):
            bind_status_to_source_key({"state": "ARRIVED"}, None)


if __name__ == "__main__":
    unittest.main()
