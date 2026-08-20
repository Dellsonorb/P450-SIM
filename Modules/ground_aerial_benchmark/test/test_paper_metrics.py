import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.paper_metrics import (  # noqa: E402
    PaperMetricError,
    summarize_paper_benchmark,
)
from ground_aerial_benchmark.paper_scenarios import (  # noqa: E402
    canonical_paper_scenario_hash,
    load_paper_matrix,
)


class PaperMetricsTest(unittest.TestCase):
    def setUp(self):
        self.matrix = load_paper_matrix(
            str(PACKAGE / "config" / "paper_benchmark_matrix.yaml"))

    def trials(self):
        rows = []
        for scenario in self.matrix.scenarios:
            for strategy in self.matrix.strategies:
                detected = not (scenario.condition.startswith("O1") and
                                strategy == "ground")
                navigated = detected and scenario.condition.endswith("T0")
                refined = navigated
                grasped = refined
                rows.append({
                    "scenario_id": scenario.scenario_id,
                    "difficulty": scenario.condition,
                    "strategy": strategy,
                    "scenario_hash": canonical_paper_scenario_hash(scenario),
                    "downstream_source_hash": "frozen-ground-tree",
                    "infrastructure_complete": True,
                    "initial_detection_success": detected,
                    "coarse_pose_error": ({
                        "xy": 0.025, "z": 0.01,
                        "position": 0.027, "yaw": 0.04,
                    } if detected else None),
                    "coarse_perception_time": (
                        18.0 if strategy == "ground" else 12.0),
                    "approach_success": detected,
                    "navigation_success": navigated,
                    "refine_success": refined,
                    "planning_success": grasped,
                    "grasp_success": grasped,
                    "end_to_end_success": grasped,
                    "total_task_time": 90.0 if grasped else 35.0,
                    "failure_stage": ("" if grasped else
                                      ("initial_detection" if not detected
                                       else "navigation")),
                    "p450_flight_time": (
                        16.0 if strategy == "aerial" else None),
                    "p450_flight_distance": (
                        2.2 if strategy == "aerial" else None),
                    "brick_lift": 0.12 if grasped else 0.0,
                    "ground_refine_pose_error": ({
                        "xy": 0.004, "z": 0.002,
                        "position": 0.0045, "yaw": 0.007,
                    } if refined else None),
                    "navigation_error": ({"xy": 0.018, "yaw": 0.012}
                                         if navigated else None),
                })
        return rows

    def test_summarizes_exact_thirty_six_trials_by_condition(self):
        summary = summarize_paper_benchmark(self.trials(), self.matrix)
        self.assertEqual(36, summary["completion_count"])
        self.assertEqual(18, summary["scenario_count"])
        self.assertEqual(
            0.0,
            summary["by_condition"]["O1T0"]["ground"]
                   ["initial_detection_rate"],
        )
        self.assertEqual(
            1.0,
            summary["by_condition"]["O1T0"]["aerial"]
                   ["end_to_end_rate"],
        )
        self.assertEqual(
            {"numerator": 6, "denominator": 6, "rate": 1.0},
            summary["by_condition"]["O1T0"]["aerial"]
                   ["navigation_given_valid_coarse"],
        )
        self.assertEqual(
            {"numerator": 0, "denominator": 0, "rate": None},
            summary["by_condition"]["O1T0"]["ground"]
                   ["navigation_given_valid_coarse"],
        )
        self.assertEqual(
            {"numerator": 6, "denominator": 6, "rate": 1.0},
            summary["by_condition"]["O1T0"]["aerial"]
                   ["grasp_given_successful_refine"],
        )
        self.assertEqual(
            1.0, summary["paired_deltas"]["O1T0"]["end_to_end_rate"])
        self.assertTrue(summary["o1t0_task_benefit"])
        self.assertTrue(summary["t1_pose_only_insufficient"])
        self.assertEqual(
            6,
            summary["failure_distribution"]["O1T0"]["ground"]
                   ["initial_detection"],
        )

    def test_rejects_incomplete_pair_wrong_geometry_and_source_drift(self):
        rows = self.trials()
        with self.assertRaisesRegex(PaperMetricError, "36"):
            summarize_paper_benchmark(rows[:-1], self.matrix)
        rows = self.trials()
        rows[1]["scenario_hash"] = "wrong"
        with self.assertRaisesRegex(PaperMetricError, "scenario hash"):
            summarize_paper_benchmark(rows, self.matrix)
        rows = self.trials()
        rows[1]["downstream_source_hash"] = "changed"
        with self.assertRaisesRegex(PaperMetricError, "downstream"):
            summarize_paper_benchmark(rows, self.matrix)

    def test_rejects_infrastructure_failure_and_false_e2e(self):
        rows = self.trials()
        rows[0]["infrastructure_complete"] = False
        with self.assertRaisesRegex(PaperMetricError, "infrastructure"):
            summarize_paper_benchmark(rows, self.matrix)
        rows = self.trials()
        rows[0]["brick_lift"] = 0.09
        with self.assertRaisesRegex(PaperMetricError, "end-to-end"):
            summarize_paper_benchmark(rows, self.matrix)


if __name__ == "__main__":
    unittest.main()
