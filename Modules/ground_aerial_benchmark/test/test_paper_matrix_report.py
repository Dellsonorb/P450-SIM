import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.paper_matrix_report import (  # noqa: E402
    paper_comparison_rows,
    render_paper_markdown,
)


class PaperMatrixReportTest(unittest.TestCase):
    def summary(self):
        group = {
            "trial_count": 4,
            "initial_detection_rate": 0.5,
            "approach_rate": 0.5,
            "navigation_rate": 0.25,
            "refine_rate": 0.25,
            "planning_rate": 0.25,
            "grasp_rate": 0.25,
            "end_to_end_rate": 0.25,
            "navigation_given_valid_coarse": {
                "numerator": 1, "denominator": 2, "rate": 0.5},
            "grasp_given_successful_refine": {
                "numerator": 1, "denominator": 1, "rate": 1.0},
            "coarse_pose_error": {"xy": {"mean": 0.02}},
            "ground_refine_pose_error": {"xy": {"mean": 0.004}},
            "navigation_error": {
                "xy": {"mean": 0.015}, "yaw": {"mean": 0.01}},
            "coarse_perception_time": {"mean": 25.0},
            "total_task_time": {"mean": 70.0},
            "p450_flight_time": {"mean": 20.0},
            "p450_flight_distance": {"mean": 3.0},
        }
        aerial = dict(group)
        aerial.update({
            "initial_detection_rate": 1.0,
            "end_to_end_rate": 0.75,
            "navigation_given_valid_coarse": {
                "numerator": 3, "denominator": 4, "rate": 0.75},
        })
        return {
            "completion_count": 36,
            "by_condition": {
                condition: {"ground": group, "aerial": aerial}
                for condition in ("O0T0", "O1T0", "O0T1", "O1T1")
            },
            "failure_distribution": {
                condition: {
                    "ground": {"initial_detection": 2},
                    "aerial": {"navigation": 1},
                }
                for condition in ("O0T0", "O1T0", "O0T1", "O1T1")
            },
            "o1t0_task_benefit": True,
            "t1_pose_only_insufficient": True,
        }

    def test_comparison_has_exact_eight_condition_strategy_rows(self):
        rows = paper_comparison_rows(self.summary())
        self.assertEqual(8, len(rows))
        self.assertEqual(("O0T0", "ground"),
                         (rows[0]["condition"], rows[0]["strategy"]))
        self.assertEqual(0.5, rows[0]["nav_given_coarse_rate"])
        self.assertEqual(1.0, rows[0]["grasp_given_refine_rate"])

    def test_markdown_answers_both_paper_questions_and_prints_funnel(self):
        text = render_paper_markdown(self.summary(), [])
        self.assertIn("36/36", text)
        self.assertIn("O1T0 task-level benefit: YES", text)
        self.assertIn("T1 pose-only insufficiency observed: YES", text)
        self.assertIn("P(Nav|coarse)", text)
        self.assertIn("P(Grasp|refine)", text)
        self.assertIn("initial_detection", text)


if __name__ == "__main__":
    unittest.main()
