#!/usr/bin/env python3
import csv
import json
import pathlib
import tempfile
import unittest

from paper_benchmark.analysis import analyze_roots, write_analysis
from paper_benchmark.plotting import generate_plots


def _trial(root, name, *, paper=True, infrastructure=True, invalid=False,
           success=True, missing_path=False, failure_stage=None):
    trial = root / name
    trial.mkdir()
    scenario = {
        "scenario_id": name,
        "family": "O1T0" if "occluded" in name else "O0T0",
        "environment": {"occlusion_class": "O1" if "occluded" in name else "O0",
                        "traversability_class": "T0"},
    }
    metrics = {
        "trial_status": ("INVALID_TRIAL" if invalid else
                         "SUCCESS" if success else
                         "INFRASTRUCTURE_FAILED" if not infrastructure else
                         "TASK_FAILED"),
        "infrastructure": {"complete": infrastructure},
        "perception": {
            "detection_success": True,
            "coarse_pose_error": {"position": 0.02},
            "coarse_perception_time": 3.0,
            "aerial_map": {"coverage": 0.7, "free_ratio": 0.5,
                           "occupied_ratio": 0.2, "unknown_ratio": 0.3},
            "p450_flight_time": 4.0, "p450_flight_distance": 5.0,
        },
        "navigation": {
            "approach_generation": True, "success": True,
            "xy_error": 0.01, "yaw_error": 0.02,
            "path_length": None if missing_path else 2.0, "time": 6.0,
            "approach_selection_time": 0.4,
            "candidate_count": 9, "feasible_candidate_count": 3,
        },
        "manipulation": {
            "refine_success": success, "planning_success": success,
            "grasp_success": success, "lift_height": 0.12 if success else None,
            "refine_error": {"position": 0.003} if success else None,
        },
        "end_to_end": {
            "retrieval_success": success, "total_task_time": 20.0,
            "failure_stage": failure_stage,
        },
    }
    manifest = {
        "method": "task_aware", "trial_id": name,
        "execution_grade": {"paper_grade": paper},
        "evaluator": {"invalid_trial": invalid},
    }
    import yaml
    (trial / "scenario.yaml").write_text(yaml.safe_dump(scenario))
    (trial / "metrics.json").write_text(json.dumps(metrics))
    (trial / "manifest.json").write_text(json.dumps(manifest))


class AnalysisPipelineTest(unittest.TestCase):
    def test_filtering_nulls_and_confidence_intervals(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            _trial(root, "clear_success", success=True, missing_path=True)
            _trial(root, "occluded_refine_fail", success=False,
                   failure_stage="REFINE_FAILED")
            _trial(root, "invalid", invalid=True)
            _trial(root, "infra", infrastructure=False, success=False)
            _trial(root, "development", paper=False)
            result = analyze_roots([root])
            self.assertEqual(len(result["summary"]), 5)
            included = [row for row in result["summary"]
                        if row["included_in_scientific_stats"]]
            self.assertEqual(len(included), 2)
            success = next(row for row in included
                           if row["scenario_id"] == "clear_success")
            self.assertIsNone(success["path_length"])
            method = result["method_summary"][0]
            self.assertEqual(method["total_valid_trials"], 2)
            self.assertEqual(method["e2e_success_count"], 1)
            self.assertAlmostEqual(method["e2e_success_rate"], 0.5)
            self.assertLess(method["e2e_ci_low"], 0.5)
            self.assertGreater(method["e2e_ci_high"], 0.5)
            self.assertEqual(result["exclusions"]["invalid_trial"], 1)
            self.assertEqual(result["exclusions"]["infrastructure_failed"], 1)
            self.assertEqual(result["exclusions"]["non_paper_grade"], 1)

    def test_writes_required_csvs_with_empty_cell_for_null(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            out = root / "analysis"
            _trial(root, "clear_success", missing_path=True)
            write_analysis(analyze_roots([root]), out)
            expected = {
                "summary.csv", "method_summary.csv", "scenario_summary.csv",
                "stage_success.csv", "failure_distribution.csv",
                "analysis_manifest.json",
            }
            self.assertEqual({item.name for item in out.iterdir()}, expected)
            with (out / "summary.csv").open(newline="") as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual(row["path_length"], "")

    def test_generates_five_publication_plot_types_as_pdf_and_png(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            analysis = root / "analysis"
            figures = root / "figures"
            _trial(root, "clear_success")
            _trial(root, "occluded_refine_fail", success=False,
                   failure_stage="REFINE_FAILED")
            write_analysis(analyze_roots([root]), analysis)
            manifest = generate_plots(analysis, figures)
            self.assertEqual(len(manifest["artifacts"]), 10)
            for name in (
                    "e2e_success", "stage_funnel", "scenario_family_success",
                    "failure_distribution", "task_cost"):
                for extension in ("pdf", "png"):
                    path = figures / (name + "." + extension)
                    self.assertTrue(path.is_file())
                    self.assertGreater(path.stat().st_size, 100)


if __name__ == "__main__":
    unittest.main()
