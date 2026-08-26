#!/usr/bin/env python3
import pathlib
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from irm_base_placement.map_generation import (  # noqa: E402
    SampleSpec,
    build_reachability_samples,
    clean_metadata_text,
)


class MapGenerationTest(unittest.TestCase):
    def test_metadata_text_is_canonicalized_without_shell_newlines(self):
        self.assertEqual("noetic", clean_metadata_text(" noetic\n"))

    def test_counts_only_full_pregrasp_and_grasp_solutions(self):
        specs = [SampleSpec("s0", 0.67, 0.0, 0.0)]

        def evaluate(spec, seed, phase):
            del spec
            if seed == 0:
                return True, 0.50 if phase == "pregrasp" else 0.40
            if seed == 1 and phase == "pregrasp":
                return True, 0.80
            return False, None

        samples = build_reachability_samples(specs, 3, evaluate)
        self.assertEqual(1, len(samples))
        self.assertEqual(1, samples[0]["successful_seeds"])
        self.assertEqual(3, samples[0]["tested_seeds"])
        self.assertAlmostEqual(1.0 / 3.0, samples[0]["reachability"])
        self.assertAlmostEqual(0.40, samples[0]["joint_margin"])

    def test_drops_sample_with_no_complete_solution(self):
        result = build_reachability_samples(
            [SampleSpec("s0", 0.67, 0.0, 0.0)], 2,
            lambda spec, seed, phase: (phase == "pregrasp", 0.5))
        self.assertEqual([], result)


if __name__ == "__main__":
    unittest.main()
