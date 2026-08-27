#!/usr/bin/env python3
import pathlib
import unittest

from paper_benchmark.paper_experiment import (
    PaperExperimentError,
    load_paper_experiment,
    validate_paper_experiment,
)


ROOT = pathlib.Path(__file__).resolve().parents[1]


class PaperExperimentConfigTest(unittest.TestCase):
    def test_pilot_and_formal_each_cover_all_canonical_families(self):
        config = ROOT / "config/paper_experiments"
        for directory, split in (("pilot", "development"),
                                 ("formal", "evaluation")):
            files = sorted((config / directory).glob("*.yaml"))
            self.assertEqual(len(files), 5)
            documents = [load_paper_experiment(path, split) for path in files]
            self.assertEqual(
                {item["family"] for item in documents},
                {"O0T0", "O1T0", "O0T1", "O1T1", "T2"})
            self.assertEqual(len({item["scenario_id"] for item in documents}), 5)

    def test_o1t0_is_occluded_without_traversal_confound(self):
        path = ROOT / "config/paper_experiments/formal/O1T0.yaml"
        document = load_paper_experiment(path, "evaluation")
        roles = [item["role"] for item in document["environment"]["obstacles"]]
        self.assertIn("occlusion", roles)
        self.assertNotIn("traversal", roles)

    def test_expected_property_cannot_leak_algorithm_result(self):
        path = ROOT / "config/paper_experiments/pilot/O0T0.yaml"
        document = dict(load_paper_experiment(path, "development"))
        document["expected_scientific_property"] = "task-aware should succeed"
        with self.assertRaisesRegex(PaperExperimentError, "leaks"):
            validate_paper_experiment(document)


if __name__ == "__main__":
    unittest.main()
