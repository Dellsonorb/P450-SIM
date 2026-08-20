#!/usr/bin/env python3
from pathlib import Path
import importlib.util
import json
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
MODULES = PACKAGE.parent
BENCHMARK_SOURCE = MODULES / "ground_aerial_benchmark" / "src"
M4_SOURCE = PACKAGE / "src"
for source in (str(BENCHMARK_SOURCE), str(M4_SOURCE)):
    if source not in sys.path:
        sys.path.insert(0, source)

from ground_aerial_benchmark.paper_scenarios import load_paper_scenario


BASELINE = "63b6a84206c4708092bff25bb3234a92d51c6c83"
PARAMETER_SHA256 = \
    "f005184783af0e723eea4041bd5da29f55ff17a461a1b9fcdf365443c363c464"
SCENARIOS = (
    "clear_nominal",
    "blocked_upper_alt_feasible",
    "blocked_lower_alt_feasible",
    "no_task_feasible",
)


class M41BenefitContractTest(unittest.TestCase):
    def setUp(self):
        self.config = PACKAGE / "config" / "m41_benefit_scenarios.yaml"
        self.runner = PACKAGE / "scripts" / "run_m41_benefit_smoke.py"
        self.single = PACKAGE / "scripts" / "run_m41_single.bash"
        self.monitor = PACKAGE / "scripts" / "m41_benefit_monitor.py"
        self.manifest = PACKAGE / "scripts" / "write_m41_manifest.py"
        self.summary = PACKAGE / "scripts" / "write_m41_summary.py"
        self.launch = PACKAGE / "launch" / "m41_trial.launch"

    def test_exact_four_scenarios_and_eight_predeclared_trials(self):
        document = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        self.assertEqual(4, document["expected_scenario_count"])
        self.assertEqual(8, document["expected_trial_count"])
        self.assertEqual(["pose_only", "task_aware"], document["modes"])
        self.assertEqual(BASELINE, document["frozen_m4_git_head"])
        self.assertEqual(PARAMETER_SHA256,
                         document["frozen_parameter_sha256"])
        self.assertEqual(SCENARIOS,
                         tuple(item["id"] for item in document["scenarios"]))
        self.assertEqual({
            "clear_nominal": "nominal",
            "blocked_upper_alt_feasible": "benefit",
            "blocked_lower_alt_feasible": "benefit",
            "no_task_feasible": "no_solution",
        }, document["roles"])
        self.assertEqual({
            "clear_nominal": {
                "pose_only": "e2e_success",
                "task_aware": "e2e_success",
            },
            "blocked_upper_alt_feasible": {
                "pose_only": "baseline_approach_failure",
                "task_aware": "e2e_success",
            },
            "blocked_lower_alt_feasible": {
                "pose_only": "baseline_approach_failure",
                "task_aware": "e2e_success",
            },
            "no_task_feasible": {
                "pose_only": "safe_reject",
                "task_aware": "safe_reject",
            },
        }, document["expectations"])

        scenarios = {item["id"]: load_paper_scenario(item)
                     for item in document["scenarios"]}
        self.assertFalse(scenarios["clear_nominal"].obstacles)
        for identifier, expected_y, expected_yaw in (
                ("blocked_upper_alt_feasible", 0.40, 0.349066),
                ("blocked_lower_alt_feasible", -0.40, -0.349066)):
            scenario = scenarios[identifier]
            self.assertTrue(scenario.initial_geometry_clear())
            self.assertTrue(scenario.p450_visibility_clear())
            self.assertEqual(1, len(scenario.obstacles))
            self.assertEqual("traversal", scenario.obstacles[0].role)
            self.assertAlmostEqual(expected_y, scenario.obstacles[0].pose[1])
            self.assertAlmostEqual(expected_yaw, scenario.brick_pose[3])
        no_solution = scenarios["no_task_feasible"]
        self.assertTrue(no_solution.initial_geometry_clear())
        self.assertFalse(no_solution.has_clear_frozen_route())

    def test_pair_evaluator_requires_two_conversions_no_nominal_regression(self):
        from task_aware_approach.benefit_smoke import evaluate_benefit

        def trial(scenario_id, mode, e2e, nav, safe=False,
                  selected="radial_045"):
            return {
                "scenario_id": scenario_id,
                "approach_mode": mode,
                "scenario_hash": "hash-" + scenario_id,
                "accepted": True,
                "initial_detection_success": True,
                "navigation_success": nav,
                "refine_success": e2e,
                "grasp_success": e2e,
                "end_to_end_success": e2e,
                "safe_reject": safe,
                "selected_candidate": ({"id": selected}
                                       if selected else None),
                "m4_algorithm_git_head": BASELINE,
                "frozen_parameter_sha256": PARAMETER_SHA256,
                "common_downstream_source_hash": "same-downstream",
                "p450_source_hash": "same-p450",
            }

        trials = [
            trial("clear_nominal", "pose_only", True, True,
                  selected="direct"),
            trial("clear_nominal", "task_aware", True, True),
            trial("blocked_upper_alt_feasible", "pose_only", False, False,
                  selected=None),
            trial("blocked_upper_alt_feasible", "task_aware", True, True),
            trial("blocked_lower_alt_feasible", "pose_only", False, False,
                  selected=None),
            trial("blocked_lower_alt_feasible", "task_aware", True, True),
            trial("no_task_feasible", "pose_only", False, False, True,
                  selected=None),
            trial("no_task_feasible", "task_aware", False, False, True,
                  selected=None),
        ]
        result = evaluate_benefit(trials)
        self.assertTrue(result["directional_benefit"])
        self.assertEqual(2, result["converted_scenario_count"])
        self.assertTrue(result["nominal_no_regression"])
        self.assertTrue(result["no_solution_safe"])

        trials[3]["end_to_end_success"] = False
        trials[3]["refine_success"] = False
        trials[3]["grasp_success"] = False
        self.assertFalse(evaluate_benefit(trials)["directional_benefit"])

    def test_manifest_records_scientific_mismatch_instead_of_losing_trial(self):
        spec = importlib.util.spec_from_file_location(
            "write_m41_manifest", str(self.manifest))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        observed = {
            "e2e_success": True,
            "baseline_approach_failure": False,
            "safe_reject": False,
        }
        accepted, errors = module._evaluate_expectation(
            "baseline_approach_failure", observed, [])
        self.assertFalse(accepted)
        self.assertEqual(
            ["EXPECTATION_NOT_MET:baseline_approach_failure"], errors)
        accepted, errors = module._evaluate_expectation(
            "e2e_success", observed, [])
        self.assertTrue(accepted)
        self.assertEqual([], errors)

    def test_runner_is_fixed_paired_single_pass_without_tuning_or_retry(self):
        for path in (self.runner, self.single, self.monitor,
                     self.manifest, self.summary):
            self.assertTrue(path.is_file(), "missing {}".format(path))
        source = self.runner.read_text(encoding="utf-8")
        for identifier in SCENARIOS:
            self.assertIn(identifier, source)
        self.assertIn("run_m41_single.bash", source)
        self.assertIn('("pose_only", "task_aware")', source)
        self.assertIn("subprocess.run", source)
        for forbidden in ("retry", "--limit", "weight", "threshold",
                          "paper_benchmark_matrix"):
            self.assertNotIn(forbidden, source.lower())

        single = self.single.read_text(encoding="utf-8")
        for token in (
                "m41_benefit_scenarios.yaml", "m41_trial.launch",
                "verify_m32_overlay.py", "--approach-mode",
                "frozen_parameter_sha256", "m4_algorithm_git_head",
                "common_downstream_source_hash", "p450_source_hash"):
            self.assertIn(token, single)
        preflight_start = single.index("roslaunch --files")
        preflight_end = single.index(
            "python3", preflight_start)
        self.assertIn('m41_audit_file:=',
                      single[preflight_start:preflight_end])

    def test_launch_only_switches_frozen_downstream_mode(self):
        root = ET.parse(str(self.launch)).getroot()
        includes = root.findall("include")
        self.assertEqual(1, len(includes))
        self.assertIn("m3_trial.launch", includes[0].attrib["file"])
        arguments = {item.attrib["name"]: item.attrib.get("value")
                     for item in includes[0].findall("arg")}
        self.assertEqual("$(arg approach_mode)",
                         arguments["downstream_mode"])
        text = self.launch.read_text(encoding="utf-8")
        self.assertNotIn("task_aware_approach_node.py", text)
        self.assertNotIn("approach_pose_node.py", text)
        self.assertIn("m41_benefit_monitor.py", text)

    def test_monitor_records_both_candidate_audits_and_all_e2e_stages(self):
        source = self.monitor.read_text(encoding="utf-8")
        for token in (
                '"/m4/task_feasibility"', '"/bunker/approach_status"',
                '"/bunker/approach_pose"', '"/move_base/goal"',
                '"/ground_pick/status"',
                '"/arm_controller/follow_joint_trajectory/goal"',
                "candidate_rejections", "selected_candidate",
                "navigation_success", "refine_success", "planning_success",
                "grasp_success", "end_to_end_success", "brick_lift"):
            self.assertIn(token, source)


if __name__ == "__main__":
    unittest.main()
