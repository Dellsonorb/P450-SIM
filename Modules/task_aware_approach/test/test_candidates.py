#!/usr/bin/env python3
import math
import unittest

try:
    from task_aware_approach.model import (
        MeasurementKey,
        generate_candidates,
        normalize_angle,
    )
    MODEL_IMPORT_ERROR = None
except ImportError as error:
    MeasurementKey = generate_candidates = normalize_angle = None
    MODEL_IMPORT_ERROR = error


class CandidateGenerationTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(
            MODEL_IMPORT_ERROR,
            "candidate model is not implemented: {}".format(MODEL_IMPORT_ERROR),
        )
        self.key = MeasurementKey(12, 34, 5)
        self.brick = (1.4, 0.1, 0.7)
        self.current = (0.0, 0.0, 0.0)

    def generate(self, **overrides):
        values = {
            "brick_pose": self.brick,
            "current_pose": self.current,
            "source_key": self.key,
            "work_distance": 0.67,
            "arm_offset": (0.15, 0.0),
            "radial_count": 8,
        }
        values.update(overrides)
        return generate_candidates(**values)

    def test_generates_eight_brick_radials_plus_unique_direct_candidate(self):
        candidates = self.generate()

        self.assertEqual(9, len(candidates))
        self.assertEqual(
            ["radial_{:03d}".format(index * 45) for index in range(8)]
            + ["direct"],
            [candidate.identifier for candidate in candidates],
        )
        self.assertEqual(len(candidates), len({
            round(candidate.yaw, 8) for candidate in candidates
        }))

    def test_every_candidate_faces_brick_and_preserves_measurement_identity(self):
        for priority, candidate in enumerate(self.generate()):
            dx = self.brick[0] - candidate.x
            dy = self.brick[1] - candidate.y
            bearing = math.atan2(dy, dx)
            self.assertAlmostEqual(0.0, normalize_angle(bearing - candidate.yaw), places=7)
            self.assertAlmostEqual(0.82, math.hypot(dx, dy), places=7)
            self.assertEqual(0.67, candidate.work_distance)
            self.assertEqual(self.key, candidate.source_key)
            self.assertEqual(priority, candidate.priority)
            self.assertTrue(all(math.isfinite(value) for value in (
                candidate.x, candidate.y, candidate.yaw,
                candidate.work_distance,
            )))

    def test_pose_only_axes_are_a_strict_subset_of_radial_lattice(self):
        headings = [candidate.yaw for candidate in self.generate()]
        pose_only_axes = (
            self.brick[2], self.brick[2] + math.pi,
            self.brick[2] + math.pi / 2.0,
            self.brick[2] - math.pi / 2.0,
        )
        for expected in pose_only_axes:
            self.assertTrue(any(
                abs(normalize_angle(actual - expected)) <= 1e-8
                for actual in headings
            ))

    def test_duplicate_direct_heading_is_removed(self):
        candidates = self.generate(
            brick_pose=(1.0, 0.0, 0.0),
            current_pose=(0.0, 0.0, 0.0),
        )
        self.assertEqual(8, len(candidates))
        self.assertNotIn("direct", [candidate.identifier for candidate in candidates])

    def test_lateral_arm_offset_is_applied_in_candidate_frame(self):
        candidate = self.generate(
            brick_pose=(1.0, 1.0, 0.0),
            arm_offset=(0.15, 0.02),
        )[0]
        self.assertAlmostEqual(0.18, candidate.x)
        self.assertAlmostEqual(0.98, candidate.y)

    def test_rejects_invalid_identity_counts_and_nonfinite_geometry(self):
        with self.assertRaises(ValueError):
            MeasurementKey(1, 1_000_000_000, 0)
        with self.assertRaises(ValueError):
            MeasurementKey(True, 0, 0)
        with self.assertRaises(ValueError):
            self.generate(radial_count=0)
        with self.assertRaises(ValueError):
            self.generate(radial_count=7)
        with self.assertRaises(ValueError):
            self.generate(brick_pose=(math.nan, 0.0, 0.0))
        with self.assertRaises(ValueError):
            self.generate(work_distance=-0.1)


if __name__ == "__main__":
    unittest.main()
