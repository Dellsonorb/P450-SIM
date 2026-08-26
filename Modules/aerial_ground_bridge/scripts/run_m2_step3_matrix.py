#!/usr/bin/env python3
"""Run and bind the bounded M2 Step 3 complete-task matrix."""

import argparse
import copy
import datetime
import hashlib
import json
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

import yaml


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
SOURCE = PACKAGE / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

from aerial_ground_bridge.step3_matrix import summarize_matrix  # noqa: E402


GROUND_ROOT = pathlib.Path(os.environ.get(
    "P450_GROUND_AUTHORITY", str(REPO / ".external" / "ground-authority")))
GROUND_COMMIT = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
DEFAULT_MATRIX = PACKAGE / "config" / "m2_step3_matrix.yaml"
BASE_SCENARIO = PACKAGE / "config" / "m2_step3_scenario.yaml"
BASE_VIEWPOINT = PACKAGE / "config" / "m2_step3_viewpoint.yaml"
SINGLE_RUNNER = PACKAGE / "scripts" / "run_m2_step3_single.bash"
RESULT_PARENT = PACKAGE / "docs" / "results" / "m2_step3_matrix"


def _git(root, *arguments):
    return subprocess.check_output(
        ["git", "-C", str(root)] + list(arguments), text=True).strip()


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _load_json(path):
    if not path.is_file():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path, payload):
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")


def _assert_clean_frozen_sources():
    if _git(REPO, "status", "--porcelain=v1", "--untracked-files=all"):
        raise RuntimeError("M2 repository must be clean before matrix launch")
    if _git(GROUND_ROOT, "rev-parse", "HEAD") != GROUND_COMMIT:
        raise RuntimeError("Ground authority commit changed")
    if _git(GROUND_ROOT, "status", "--porcelain=v1", "--untracked-files=all"):
        raise RuntimeError("Ground authority worktree is not clean")


def _build_trial_inputs(item, input_root):
    scenario = yaml.safe_load(BASE_SCENARIO.read_text(encoding="utf-8"))
    viewpoint = yaml.safe_load(BASE_VIEWPOINT.read_text(encoding="utf-8"))
    scenario_id = str(item["id"])
    scenario["scenario_id"] = scenario_id
    scenario["brick_pose"] = list(item["brick_pose"])
    scenario["p450_initial"] = list(item["p450_initial"])
    scenario["viewpoint"] = {
        "id": scenario_id,
        "world_pose": list(item["viewpoint_world_pose"]),
        "command_pose": list(item["viewpoint_command_pose"]),
    }
    command = item["viewpoint_command_pose"]
    viewpoint["viewpoints"] = [{
        "id": scenario_id,
        "position": list(command[:3]),
        "yaw": command[3],
    }]
    scenario_path = input_root / (scenario_id + "-scenario.yaml")
    viewpoint_path = input_root / (scenario_id + "-viewpoint.yaml")
    scenario_path.write_text(
        yaml.safe_dump(scenario, sort_keys=False), encoding="utf-8")
    viewpoint_path.write_text(
        yaml.safe_dump(viewpoint, sort_keys=False), encoding="utf-8")
    return scenario_path, viewpoint_path


def _copy_trial(trial_source, trial_destination):
    if trial_source.is_dir():
        shutil.copytree(str(trial_source), str(trial_destination))
    else:
        trial_destination.mkdir(parents=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(DEFAULT_MATRIX))
    parser.add_argument(
        "--matrix-id",
        default=datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    arguments = parser.parse_args()

    _assert_clean_frozen_sources()
    config_path = pathlib.Path(arguments.config).resolve()
    document = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    expected_count = int(document["expected_count"])
    scenarios = document["scenarios"]
    if expected_count < 4 or expected_count > 6 or len(scenarios) != expected_count:
        raise RuntimeError("matrix requires exactly 4--6 declared scenarios")

    source_head = _git(REPO, "rev-parse", "HEAD")
    source_tree = _git(REPO, "rev-parse", "HEAD:Modules/aerial_ground_bridge")
    temporary_root = pathlib.Path(tempfile.mkdtemp(prefix="m2_step3_matrix_"))
    trial_parent = temporary_root / "trials"
    input_root = temporary_root / "inputs"
    trial_parent.mkdir()
    input_root.mkdir()
    trials = []

    for item in scenarios:
        scenario_id = str(item["id"])
        scenario_path, viewpoint_path = _build_trial_inputs(item, input_root)
        launcher_log = temporary_root / (scenario_id + "-launcher.log")
        environment = os.environ.copy()
        environment["M2_STEP3_RUN_PARENT"] = str(trial_parent)
        command = [
            "timeout", "--signal=INT", "--kill-after=20s", "520s",
            str(SINGLE_RUNNER), "--gui=false", "--run-id", scenario_id,
            "--scenario", str(scenario_path),
            "--viewpoint", str(viewpoint_path),
        ]
        with launcher_log.open("w", encoding="utf-8") as stream:
            completed = subprocess.run(
                command, env=environment, stdout=stream,
                stderr=subprocess.STDOUT, text=True)
        trial_root = trial_parent / scenario_id
        manifest = _load_json(trial_root / "manifest.json")
        result = _load_json(trial_root / "result.json")
        launch_exit_code = completed.returncode
        if manifest is not None:
            launch_exit_code = int(
                manifest.get("launch_exit_code", launch_exit_code))
        trials.append({
            "scenario_id": scenario_id,
            "exit_code": launch_exit_code,
            "runner_exit_code": completed.returncode,
            "result": result,
            "manifest": manifest,
            "source": trial_root,
            "launcher_log": launcher_log,
        })

    summary = summarize_matrix(trials, expected_count)
    result_root = RESULT_PARENT / arguments.matrix_id
    if result_root.exists():
        raise RuntimeError("matrix result directory already exists")
    result_root.mkdir(parents=True)
    shutil.copy2(str(config_path), str(result_root / "matrix.yaml"))
    trial_manifest_entries = []
    for trial in trials:
        scenario_id = trial["scenario_id"]
        destination = result_root / "trials" / scenario_id
        destination.parent.mkdir(exist_ok=True)
        _copy_trial(trial["source"], destination)
        shutil.copy2(
            str(trial["launcher_log"]),
            str(destination / "launcher.log"))
        provenance = _load_json(destination / "provenance.json") or {}
        if provenance.get("m2_git_head") != source_head:
            summary["acceptance_passed"] = False
        if provenance.get("ground_git_head") != GROUND_COMMIT:
            summary["acceptance_passed"] = False
        artifacts = {}
        for path in sorted(destination.iterdir()):
            if path.is_file():
                artifacts[path.name] = _sha256(path)
        trial_manifest_entries.append({
            "scenario_id": scenario_id,
            "launch_exit_code": trial["exit_code"],
            "runner_exit_code": trial["runner_exit_code"],
            "artifacts": artifacts,
        })

    _write_json(result_root / "summary.json", summary)
    matrix_manifest = {
        "acceptance_passed": summary["acceptance_passed"],
        "command": " ".join(sys.argv),
        "matrix_config_sha256": _sha256(result_root / "matrix.yaml"),
        "m2_git_head": source_head,
        "m2_package_tree": source_tree,
        "ground_git_head": GROUND_COMMIT,
        "ground_clean_at_launch": True,
        "trial_count": len(trials),
        "trials": trial_manifest_entries,
    }
    _write_json(result_root / "matrix_manifest.json", matrix_manifest)
    print(str(result_root))
    return 0 if summary["acceptance_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
