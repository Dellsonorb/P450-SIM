#!/usr/bin/env python3
"""Verify public RBP naming and the frozen numerical representation."""

import argparse
import hashlib
import json
import pathlib
import re
import subprocess

import yaml


MAP_SHA256 = "915e8a2faf8651d0ec900a3b7594605d169abeac851d6d3e1b0076bb66ed9d82"
NUMERIC_CONFIG_SHA256 = \
    "ee5cb0fb1e741f418fcbfc80d6e898468c137ad76789877cf0b6cebac9f23bc6"
FROZEN_SOURCE_COMMIT = "4c8f438b2f25213b6e30c5ae49451d87c3978d91"


def _numeric(value):
    if isinstance(value, dict):
        return {key: _numeric(item) for key, item in sorted(value.items())
                if not isinstance(item, str)}
    if isinstance(value, list):
        return [_numeric(item) for item in value]
    if isinstance(value, (int, float, bool)) or value is None:
        return value
    return None


def _git_blob(root, relative):
    return subprocess.check_output([
        "git", "-C", str(root), "show",
        FROZEN_SOURCE_COMMIT + ":" + relative,
    ])


def audit(root):
    baseline = root / "Modules/paper_benchmark/config/baseline.yaml"
    orchestrator = root / "Modules/paper_benchmark/scripts/paper_trial_orchestrator.py"
    adapters = root / "Modules/paper_benchmark/src/paper_benchmark/adapters.py"
    scenario_dir = root / "Modules/paper_benchmark/config/scenarios"
    rbp_root = root / "Modules/baselines/irm_base_placement"
    active = [baseline, orchestrator, adapters]
    active.extend(sorted(scenario_dir.glob("*.yaml")))
    forbidden = re.compile(
        r"(?:method\s*:\s*irm\b|[\"']irm[\"']|_irm\.yaml\b)", re.I)
    naming_violations = []
    for path in active:
        text = path.read_text(encoding="utf-8")
        if forbidden.search(text):
            naming_violations.append(str(path.relative_to(root)))

    map_path = rbp_root / "config/aubo_i5_side_up_rbp.json"
    map_bytes = map_path.read_bytes()
    map_document = json.loads(map_bytes.decode("utf-8"))
    config = yaml.safe_load((
        rbp_root / "config/rbp_base_placement.yaml").read_text(
            encoding="utf-8"))
    numeric_bytes = json.dumps(
        _numeric(config), sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    frozen_map = _git_blob(
        root,
        "Modules/baselines/irm_base_placement/config/"
        "aubo_i5_side_up_irm.json",
    )
    frozen_config = yaml.safe_load(_git_blob(
        root,
        "Modules/baselines/irm_base_placement/config/"
        "irm_base_placement.yaml",
    ).decode("utf-8"))
    frozen_numeric_bytes = json.dumps(
        _numeric(frozen_config), sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    report = {
        "frozen_source_commit": FROZEN_SOURCE_COMMIT,
        "scientific_method_key": "rbp",
        "scientific_method_name": "Reachability-Based Base Placement (RBP)",
        "legacy_implementation_path": "Modules/baselines/irm_base_placement",
        "candidate_sample_count": len(map_document.get("samples", ())),
        "map_sha256": hashlib.sha256(map_bytes).hexdigest(),
        "expected_map_sha256": MAP_SHA256,
        "numeric_config_sha256": hashlib.sha256(numeric_bytes).hexdigest(),
        "frozen_map_sha256": hashlib.sha256(frozen_map).hexdigest(),
        "frozen_numeric_config_sha256": hashlib.sha256(
            frozen_numeric_bytes).hexdigest(),
        "expected_numeric_config_sha256": NUMERIC_CONFIG_SHA256,
        "naming_violations": naming_violations,
    }
    report["passed"] = bool(
        not naming_violations and report["candidate_sample_count"] == 36 and
        report["map_sha256"] == MAP_SHA256 and
        report["frozen_map_sha256"] == report["map_sha256"] and
        report["numeric_config_sha256"] == NUMERIC_CONFIG_SHA256)
    report["passed"] = bool(
        report["passed"] and
        report["frozen_numeric_config_sha256"] ==
        report["numeric_config_sha256"])
    return report


def main():
    parser = argparse.ArgumentParser()
    package = pathlib.Path(__file__).resolve().parents[1]
    parser.add_argument(
        "--repo-root", type=pathlib.Path, default=package.parents[1])
    parser.add_argument("--output", type=pathlib.Path)
    args = parser.parse_args()
    report = audit(args.repo_root.resolve())
    text = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    else:
        print(text, end="")
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
