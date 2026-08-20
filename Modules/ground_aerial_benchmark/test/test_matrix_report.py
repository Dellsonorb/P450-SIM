import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.matrix_report import (  # noqa: E402
    comparison_rows,
    render_markdown,
)


class MatrixReportTest(unittest.TestCase):
    def summary(self):
        group = {
            "trial_count": 5,
            "initial_detection_rate": 0.4,
            "approach_rate": 0.4,
            "navigation_rate": 0.4,
            "refine_rate": 0.4,
            "planning_rate": 0.2,
            "grasp_rate": 0.2,
            "end_to_end_rate": 0.2,
            "coarse_pose_error": {"xy": {"mean": 0.02}},
            "ground_refine_pose_error": {"xy": {"mean": 0.004}},
            "navigation_error": {"xy": {"mean": 0.015},
                                 "yaw": {"mean": 0.01}},
            "coarse_perception_time": {"mean": 25.0},
            "total_task_time": {"mean": 70.0},
            "p450_flight_time": {"mean": 20.0},
            "p450_flight_distance": {"mean": 3.0},
        }
        aerial = dict(group)
        aerial.update({"initial_detection_rate": 1.0,
                       "end_to_end_rate": 0.8})
        return {
            "completion_count": 30,
            "by_difficulty": {tier: {"ground": group, "aerial": aerial}
                              for tier in ("Easy", "Medium", "Hard")},
            "failure_distribution": {
                "ground": {"initial_detection": 6},
                "aerial": {"planning_failed": 1},
            },
            "initial_detection_benefit": True,
            "end_to_end_benefit": True,
            "quantitative_p450_benefit": True,
        }

    def test_comparison_contains_exact_six_tier_strategy_rows(self):
        rows = comparison_rows(self.summary())
        self.assertEqual(6, len(rows))
        self.assertEqual(("Easy", "ground"),
                         (rows[0]["difficulty"], rows[0]["strategy"]))
        self.assertEqual(0.02, rows[0]["coarse_xy_mean_m"])
        self.assertEqual(0.004, rows[0]["refine_xy_mean_m"])

    def test_markdown_reports_failures_and_task_level_benefit(self):
        text = render_markdown(self.summary(), [])
        self.assertIn("30/30", text)
        self.assertIn("initial_detection", text)
        self.assertIn("P450 task-level benefit: YES", text)


if __name__ == "__main__":
    unittest.main()
