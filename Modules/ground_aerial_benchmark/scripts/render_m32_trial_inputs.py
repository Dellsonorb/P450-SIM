#!/usr/bin/env python3
"""Render one scenario from the isolated M3.2 targeted smoke set."""

import argparse
import json
import pathlib

import yaml

import render_m3_trial_inputs as shared_renderer
from ground_aerial_benchmark.paper_scenarios import (
    canonical_paper_scenario_hash,
    load_paper_scenario,
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrix", required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--output", required=True)
    arguments = parser.parse_args()
    document = yaml.safe_load(pathlib.Path(arguments.matrix).read_text(
        encoding="utf-8"))
    matches = [item for item in document.get("scenarios", [])
               if item.get("id") == arguments.scenario_id]
    if len(matches) != 1:
        raise SystemExit("M3.2 scenario id not found exactly once")
    scenario = load_paper_scenario(matches[0])
    output = pathlib.Path(arguments.output)
    output.mkdir(parents=True, exist_ok=True)
    (output / "scenario.yaml").write_text(
        yaml.safe_dump(scenario.as_document(), sort_keys=False), encoding="utf-8")
    (output / "aerial-scenario.yaml").write_text(
        yaml.safe_dump(shared_renderer._aerial_scenario(scenario), sort_keys=False),
        encoding="utf-8")
    (output / "viewpoint.yaml").write_text(
        yaml.safe_dump(shared_renderer._viewpoint(scenario), sort_keys=False),
        encoding="utf-8")
    (output / "world.sdf").write_text(
        shared_renderer._world(scenario) + "\n", encoding="utf-8")
    (output / "traversal-obstacle.sdf").write_text(
        shared_renderer._traversal_sdf(scenario) + "\n", encoding="utf-8")
    print(json.dumps({
        "scenario_id": scenario.scenario_id,
        "difficulty": scenario.difficulty,
        "scenario_hash": canonical_paper_scenario_hash(scenario),
        "brick_pose": list(scenario.brick_pose),
        "p450_initial": list(scenario.p450_initial),
    }, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
