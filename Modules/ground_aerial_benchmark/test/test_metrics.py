import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.metrics import (  # noqa: E402
    MetricError,
    summarize_benchmark,
)
from ground_aerial_benchmark.scenarios import (  # noqa: E402
    canonical_scenario_hash,
    load_benchmark_matrix,
)


class BenchmarkMetricsTest(unittest.TestCase):
    def setUp(self):
        self.matrix = load_benchmark_matrix(
            str(PACKAGE / "config" / "benchmark_matrix.yaml"))

    def trials(self):
        trials = []
        for scenario in self.matrix.scenarios:
            ordinal = int(scenario.scenario_id.split("_")[1])
            for strategy in ("ground", "aerial"):
                detected = True
                succeeded = True
                if scenario.difficulty == "Medium" and strategy == "ground":
                    detected = succeeded = ordinal <= 3
                if scenario.difficulty == "Hard" and strategy == "ground":
                    detected = succeeded = False
                if (scenario.difficulty == "Hard" and strategy == "aerial"
                        and ordinal == 5):
                    succeeded = False
                trials.append({
                    "scenario_id": scenario.scenario_id,
                    "difficulty": scenario.difficulty,
                    "strategy": strategy,
                    "scenario_hash": canonical_scenario_hash(scenario),
                    "downstream_source_hash": "frozen-ground-tree",
                    "infrastructure_complete": True,
                    "initial_detection_success": detected,
                    "coarse_pose_error": ({
                        "xy": 0.02, "z": 0.01,
                        "position": 0.02236, "yaw": 0.03,
                    } if detected else None),
                    "ground_refine_pose_error": ({
                        "xy": 0.004, "z": 0.002,
                        "position": 0.00447, "yaw": 0.006,
                    } if succeeded else None),
                    "navigation_error": ({"xy": 0.02, "yaw": 0.01}
                                         if succeeded else None),
                    "coarse_perception_time": 10.0 if strategy == "aerial" else 20.0,
                    "approach_success": succeeded,
                    "navigation_success": succeeded,
                    "refine_success": succeeded,
                    "planning_success": succeeded,
                    "grasp_success": succeeded,
                    "end_to_end_success": succeeded,
                    "brick_lift": 0.12 if succeeded else 0.0,
                    "total_task_time": 70.0 if succeeded else 30.0,
                    "failure_stage": "" if succeeded else (
                        "initial_detection" if not detected else "navigation"),
                    "p450_flight_time": 18.0 if strategy == "aerial" else None,
                    "p450_flight_distance": 2.3 if strategy == "aerial" else None,
                })
        return trials

    def test_summarizes_exact_paired_matrix_by_tier_and_strategy(self):
        summary = summarize_benchmark(self.trials(), self.matrix)
        self.assertEqual(30, summary["completion_count"])
        self.assertEqual(1.0,
                         summary["by_difficulty"]["Easy"]["ground"]["end_to_end_rate"])
        self.assertEqual(0.6,
                         summary["by_difficulty"]["Medium"]["ground"]["initial_detection_rate"])
        self.assertEqual(0.0,
                         summary["by_difficulty"]["Hard"]["ground"]["end_to_end_rate"])
        self.assertEqual(0.8,
                         summary["by_difficulty"]["Hard"]["aerial"]["end_to_end_rate"])
        self.assertAlmostEqual(
            0.8, summary["paired_deltas"]["Hard"]["end_to_end_rate"])
        self.assertEqual(7,
                         summary["failure_distribution"]["ground"]["initial_detection"])
        self.assertTrue(summary["quantitative_p450_benefit"])
        self.assertEqual(18.0,
                         summary["by_strategy"]["aerial"]["p450_flight_time"]["mean"])
        self.assertAlmostEqual(
            0.004,
            summary["by_strategy"]["aerial"]["ground_refine_pose_error"]["xy"]["mean"])
        self.assertAlmostEqual(
            0.02,
            summary["by_strategy"]["aerial"]["navigation_error"]["xy"]["mean"])
        self.assertTrue(summary["initial_detection_benefit"])
        self.assertTrue(summary["end_to_end_benefit"])

    def test_rejects_missing_pair_geometry_mismatch_and_downstream_mismatch(self):
        trials = self.trials()
        with self.assertRaisesRegex(MetricError, "30"):
            summarize_benchmark(trials[:-1], self.matrix)
        trials = self.trials()
        trials[1]["scenario_hash"] = "wrong"
        with self.assertRaisesRegex(MetricError, "scenario hash"):
            summarize_benchmark(trials, self.matrix)
        trials = self.trials()
        trials[1]["downstream_source_hash"] = "different"
        with self.assertRaisesRegex(MetricError, "downstream"):
            summarize_benchmark(trials, self.matrix)

    def test_infrastructure_failure_is_not_counted_as_scientific_outcome(self):
        trials = self.trials()
        trials[0]["infrastructure_complete"] = False
        with self.assertRaisesRegex(MetricError, "infrastructure"):
            summarize_benchmark(trials, self.matrix)

    def test_end_to_end_requires_every_frozen_stage_and_physical_lift(self):
        for field, value in (("navigation_success", False),
                             ("refine_success", False),
                             ("planning_success", False),
                             ("grasp_success", False),
                             ("brick_lift", 0.099)):
            trials = self.trials()
            trials[0][field] = value
            with self.assertRaisesRegex(MetricError, "end-to-end"):
                summarize_benchmark(trials, self.matrix)


if __name__ == "__main__":
    unittest.main()
