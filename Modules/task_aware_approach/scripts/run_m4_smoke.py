#!/usr/bin/env python3
"""Run the fixed four-case M4 functional smoke exactly once per case."""

import argparse
import json
import pathlib
import subprocess
import sys

import yaml


EXPECTED_SCENARIOS = (
    "clear_nominal",
    "direct_blocked_side_open",
    "edge_yaw60_reachable",
    "traversal_barrier_reject",
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--gui", action="store_true")
    arguments = parser.parse_args()
    package = pathlib.Path(__file__).resolve().parents[1]
    config_path = package / "config" / "m4_smoke_scenarios.yaml"
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    identifiers = tuple(item["id"] for item in config["scenarios"])
    if identifiers != EXPECTED_SCENARIOS or config["expected_count"] != 4:
        raise SystemExit("M4 directed smoke identity mismatch")

    root = pathlib.Path(arguments.run_dir).resolve()
    if root.exists():
        raise SystemExit("M4 output already exists")
    root.mkdir(parents=True)
    trials = []
    for index, scenario_id in enumerate(EXPECTED_SCENARIOS, 1):
        trial = root / "{:02d}_{}".format(index, scenario_id)
        expectation = config["expectations"][scenario_id]
        command = [
            str(package / "scripts" / "run_m4_single.bash"),
            "--scenario-id", scenario_id,
            "--expectation", expectation,
            "--run-dir", str(trial),
            "--gui={}".format("true" if arguments.gui else "false"),
        ]
        completed = subprocess.run(command, check=False)
        manifest_path = trial / "manifest.json"
        manifest = (json.loads(manifest_path.read_text(encoding="utf-8"))
                    if manifest_path.is_file() else None)
        trials.append({
            "scenario_id": scenario_id,
            "expectation": expectation,
            "exit_code": completed.returncode,
            "manifest": manifest,
        })

    passed = sum(item["exit_code"] == 0 and item["manifest"] is not None and
                 item["manifest"].get("accepted") is True for item in trials)
    summary = {
        "state": "PASSED" if passed == 4 else "FAILED",
        "trial_count": 4,
        "passed_count": passed,
        "trials": trials,
    }
    (root / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if passed == 4 else 2


if __name__ == "__main__":
    sys.exit(main())
