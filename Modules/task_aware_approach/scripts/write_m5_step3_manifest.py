#!/usr/bin/env python3
"""Write one strict, provenance-bound M5 Step 3 trial manifest."""

import argparse
import hashlib
import json
import pathlib
import subprocess

import yaml

from task_aware_approach.m5_step3_acceptance import evaluate_step3


def _json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_manifest(run_dir, scenario_id, launch_exit_code):
    required = {
        name: run_dir / name for name in (
            "result.json", "m5-audit.json", "m4-audit.json",
            "m32-diagnostics.json", "provenance.json", "render.json",
            "scenario.yaml", "aerial-scenario.yaml", "viewpoint.yaml",
            "world.sdf", "traversal-obstacle.sdf", "runtime.log",
            "overlay-manifest.json", "overlay-verified.json",
        )
    }
    missing = [name for name, path in required.items() if not path.is_file()]
    if missing:
        raise ValueError("missing artifacts: {}".format(",".join(missing)))
    result = _json(required["result.json"])
    audit = _json(required["m5-audit.json"])
    provenance = _json(required["provenance.json"])
    viewpoint = yaml.safe_load(required["viewpoint.yaml"].read_text(
        encoding="utf-8"))
    expected_views = [str(item["id"]) for item in viewpoint["viewpoints"]]
    decision = evaluate_step3(result, audit, expected_views)

    repository = pathlib.Path(__file__).resolve().parents[3]
    current_git_head = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=str(repository), text=True
    ).strip()
    provenance_failures = []
    if int(launch_exit_code) != 0:
        provenance_failures.append("LAUNCH_EXIT_NONZERO")
    if scenario_id != result.get("scenario_id") or \
            scenario_id != provenance.get("scenario_id"):
        provenance_failures.append("SCENARIO_ID_MISMATCH")
    if provenance.get("git_head") != current_git_head:
        provenance_failures.append("GIT_HEAD_MISMATCH")
    if provenance.get("repo_clean_at_launch") is not True:
        provenance_failures.append("REPO_NOT_CLEAN_AT_LAUNCH")
    if provenance.get("ground_clean_at_launch") is not True:
        provenance_failures.append("GROUND_NOT_CLEAN_AT_LAUNCH")
    if result.get("m5_step3") is not True:
        provenance_failures.append("RESULT_NOT_M5_STEP3")

    artifact_sha256 = {
        name: _sha256(path) for name, path in sorted(required.items())
    }
    failures = decision["failures"] + provenance_failures
    failures = list(dict.fromkeys(failures))
    payload = {
        "state": "PASSED" if not failures else "FAILED",
        "accepted": not failures,
        "scenario_id": scenario_id,
        "launch_exit_code": int(launch_exit_code),
        "expected_viewpoint_ids": expected_views,
        "decision": decision,
        "coverage": decision["coverage"],
        "selected": decision["selected"],
        "ranking": decision["ranking"],
        "failures": failures,
        "provenance": provenance,
        "current_git_head": current_git_head,
        "artifact_sha256": artifact_sha256,
    }
    output = run_dir / "manifest.json"
    output.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    return payload


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--launch-exit-code", required=True, type=int)
    arguments = parser.parse_args()
    payload = write_manifest(
        pathlib.Path(arguments.run_dir), arguments.scenario_id,
        arguments.launch_exit_code)
    print(json.dumps(payload, indent=2, sort_keys=True))
    return 0 if payload["accepted"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
