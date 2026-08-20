#!/usr/bin/env python3
"""Run exactly the three fixed M5 Step 3 functional smoke cases."""

import argparse
import json
import pathlib
import subprocess

import yaml


EXPECTED_SCENARIOS = ("side_obstacle", "corridor", "single_view_shadow")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--gui", action="store_true")
    arguments = parser.parse_args()
    package = pathlib.Path(__file__).resolve().parents[1]
    matrix_path = package / "config" / "m5_step3_smoke_scenarios.yaml"
    matrix = yaml.safe_load(matrix_path.read_text(encoding="utf-8"))
    identifiers = tuple(item["id"] for item in matrix["scenarios"])
    if identifiers != EXPECTED_SCENARIOS or matrix["expected_count"] != 3:
        raise SystemExit("M5 Step 3 directed smoke identity mismatch")
    root = pathlib.Path(arguments.run_dir).resolve()
    if root.exists():
        raise SystemExit("M5 Step 3 output already exists")
    root.mkdir(parents=True)

    trials = []
    for index, scenario_id in enumerate(EXPECTED_SCENARIOS, 1):
        trial = root / "{:02d}_{}".format(index, scenario_id)
        command = [
            str(package / "scripts" / "run_m5_step3_single.bash"),
            "--scenario-id", scenario_id,
            "--run-dir", str(trial),
            "--gui={}".format("true" if arguments.gui else "false"),
        ]
        completed = subprocess.run(command, check=False)
        manifest_path = trial / "manifest.json"
        manifest = (json.loads(manifest_path.read_text(encoding="utf-8"))
                    if manifest_path.is_file() else None)
        trials.append({
            "scenario_id": scenario_id,
            "exit_code": completed.returncode,
            "manifest": manifest,
        })
    passed = sum(
        item["exit_code"] == 0 and item["manifest"] is not None and
        item["manifest"].get("accepted") is True for item in trials)
    ranking_cases = [
        item["scenario_id"] for item in trials
        if item["manifest"] is not None and
        item["manifest"].get("ranking", {}).get("changed") is True and
        item["manifest"].get("ranking", {}).get(
            "observed_free_direction") is True
    ]
    summary = {
        "state": "PASSED" if passed == 3 else "FAILED",
        "trial_count": 3,
        "passed_count": passed,
        "observed_free_ranking_change_cases": ranking_cases,
        "trials": trials,
    }
    (root / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if passed == 3 else 2


if __name__ == "__main__":
    raise SystemExit(main())
