#!/usr/bin/env python3
import math
import unittest

from task_aware_approach.model import MeasurementKey

try:
    from task_aware_approach.dense_sweep import (
        DenseSweepSpec,
        generate_dense_candidates,
        summarize_dense_sweep,
    )
    IMPORT_ERROR = None
except ImportError as error:
    IMPORT_ERROR = error


class DenseSweepTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(IMPORT_ERROR, str(IMPORT_ERROR))
        self.key = MeasurementKey(1, 2, 3)
        self.spec = DenseSweepSpec(
            bearing_step_deg=5.0,
            center_distances=(0.79, 0.805, 0.82, 0.835, 0.85),
            yaw_offsets_deg=(-5.0, 0.0, 5.0),
        )

    def test_dense_generator_is_independent_and_covers_full_annulus(self):
        candidates = generate_dense_candidates(
            brick_pose=(1.8, 0.0, 0.0), source_key=self.key,
            spec=self.spec)
        self.assertEqual(72 * 5 * 3, len(candidates))
        self.assertEqual(len(candidates), len({item.identifier
                                               for item in candidates}))
        self.assertTrue(all(item.identifier.startswith("dense_")
                            for item in candidates))
        self.assertTrue(all(item.source_key == self.key for item in candidates))
        bearings = {round(math.degrees(math.atan2(
            -item.y, 1.8 - item.x)) % 360.0, 6) for item in candidates}
        self.assertEqual(72, len(bearings))
        self.assertIn(0.0, bearings)
        self.assertIn(355.0, bearings)

    def test_candidates_preserve_position_bearing_and_independent_yaw_offset(self):
        candidates = generate_dense_candidates(
            brick_pose=(1.8, 0.0, 0.0), source_key=self.key,
            spec=self.spec)
        selected = next(item for item in candidates
                        if item.identifier == "dense_b090_d0820_o+005")
        self.assertAlmostEqual(1.8, selected.x, places=7)
        self.assertAlmostEqual(-0.82, selected.y, places=7)
        self.assertAlmostEqual(math.radians(95.0), selected.yaw, places=7)

    def test_summary_requires_all_six_physical_task_gates(self):
        valid = {
            "id": "valid", "footprint_clear": True,
            "plan_available": True, "path_clear": True,
            "target_clear": True, "manipulation_reachable": True,
            "refine_observable": True, "heading_supported": True,
        }
        blocked = dict(valid, id="blocked", path_clear=False)
        lateral = dict(valid, id="lateral", heading_supported=False)
        summary = summarize_dense_sweep((valid, blocked, lateral))
        self.assertEqual(3, summary["candidate_count"])
        self.assertEqual(2, summary["six_gate_feasible_count"])
        self.assertEqual(1, summary["runtime_feasible_count"])
        self.assertEqual(["valid"], summary["runtime_feasible_ids"])
        self.assertEqual(1, summary["rejection_counts"]["PATH_COLLISION"])
        self.assertEqual(1, summary["rejection_counts"]["HEADING_UNSUPPORTED"])

    def test_invalid_sampling_spec_fails_closed(self):
        for spec in (
                DenseSweepSpec(0.0, (0.82,), (0.0,)),
                DenseSweepSpec(7.0, (0.82,), (0.0,)),
                DenseSweepSpec(5.0, (), (0.0,)),
                DenseSweepSpec(5.0, (math.nan,), (0.0,))):
            with self.subTest(spec=spec), self.assertRaises(ValueError):
                spec.validate()


if __name__ == "__main__":
    unittest.main()
