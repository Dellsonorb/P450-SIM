#!/usr/bin/env python3
"""Run the immutable four-scenario, two-mode M4.1 paired smoke once."""

import argparse
import json
import pathlib
import subprocess
import sys

import yaml


SCENARIOS = (
    "clear_nominal",
    "blocked_upper_alt_feasible",
    "blocked_lower_alt_feasible",
    "no_task_feasible",
)
MODES = ("pose_only", "task_aware")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--gui", action="store_true")
    arguments = parser.parse_args()
    package = pathlib.Path(__file__).resolve().parents[1]
    matrix = package / "config" / "m41_benefit_scenarios.yaml"
    document = yaml.safe_load(matrix.read_text(encoding="utf-8"))
    if (tuple(item["id"] for item in document["scenarios"]) != SCENARIOS or
            tuple(document["modes"]) != MODES or
            document["expected_trial_count"] != 8):
        raise SystemExit("M4.1 paired smoke identity mismatch")
    root = pathlib.Path(arguments.run_dir).resolve()
    if root.exists():
        raise SystemExit("M4.1 output already exists")
    root.mkdir(parents=True)
    trials = []
    for scenario_index, scenario_id in enumerate(SCENARIOS, 1):
        for mode_index, approach_mode in enumerate(MODES, 1):
            relative = "{:02d}_{}_{:02d}_{}".format(
                scenario_index, scenario_id, mode_index, approach_mode)
            expectation = document["expectations"][scenario_id][approach_mode]
            command = [
                str(package / "scripts" / "run_m41_single.bash"),
                "--scenario-id", scenario_id,
                "--approach-mode", approach_mode,
                "--expectation", expectation,
                "--run-dir", str(root / relative),
                "--gui={}".format("true" if arguments.gui else "false"),
            ]
            completed = subprocess.run(command, check=False)
            trials.append({
                "scenario_id": scenario_id,
                "approach_mode": approach_mode,
                "expectation": expectation,
                "relative_run_dir": relative,
                "exit_code": completed.returncode,
            })
    index = {"trial_count": 8, "trials": trials}
    (root / "trial-index.json").write_text(
        json.dumps(index, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    summary = subprocess.run([
        sys.executable, str(package / "scripts" / "write_m41_summary.py"),
        "--run-dir", str(root),
    ], check=False)
    return summary.returncode


if __name__ == "__main__":
    raise SystemExit(main())
