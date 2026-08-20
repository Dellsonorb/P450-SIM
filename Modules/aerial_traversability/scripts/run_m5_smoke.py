#!/usr/bin/env python3
"""Run exactly the four directed M5 Gazebo traversability scenes."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import time

import yaml


EXPECTED_SCENARIOS = (
    "clear",
    "side_obstacle",
    "corridor",
    "fully_blocked",
)


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def package_source_sha256(package):
    digest = hashlib.sha256()
    for path in sorted(item for item in package.rglob("*") if item.is_file()):
        relative = path.relative_to(package)
        if relative.parts[:2] == ("docs", "results"):
            continue
        if "__pycache__" in relative.parts or path.suffix in (".pyc", ".pyo"):
            continue
        digest.update(str(relative).encode("utf-8"))
        digest.update(b"\0")
        digest.update(path.read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def command_output(command):
    try:
        return subprocess.check_output(
            command, stderr=subprocess.STDOUT, text=True, timeout=10
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return "unavailable"


def environment_identity():
    return {
        "platform": platform.platform(),
        "python": sys.version.split()[0],
        "ros_distro": os.environ.get("ROS_DISTRO", ""),
        "ros_version": os.environ.get("ROS_VERSION", ""),
        "gazebo_version": command_output(["gazebo", "--version"]),
        "execution": "native_ubuntu20_noetic_gazebo11",
    }


def artifact_hashes(root):
    return {
        str(path.relative_to(root)): sha256_file(path)
        for path in sorted(root.rglob("*"))
        if path.is_file() and path.name != "manifest.json"
    }


def write_json(path, payload):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    os.replace(str(temporary), str(path))


def refresh_manifest(root):
    manifest_path = root / "manifest.json"
    if not manifest_path.is_file():
        raise SystemExit("manifest missing for refresh")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["artifact_sha256"] = artifact_hashes(root)
    write_json(manifest_path, manifest)
    return 0


def run_trial(command, log_path, timeout):
    with log_path.open("w", encoding="utf-8") as log:
        process = subprocess.Popen(
            command,
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        try:
            return process.wait(timeout=timeout), False
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
            return process.returncode, True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--refresh-manifest", action="store_true")
    arguments = parser.parse_args()
    root = Path(arguments.output_dir).resolve()
    if arguments.refresh_manifest:
        return refresh_manifest(root)

    package = Path(__file__).resolve().parents[1]
    repository = package.parents[1]
    scenario_file = package / "config" / "smoke_scenarios.yaml"
    config = yaml.safe_load(scenario_file.read_text(encoding="utf-8"))
    identifiers = tuple(item["id"] for item in config["scenarios"])
    if identifiers != EXPECTED_SCENARIOS or int(config["expected_count"]) != 4:
        raise SystemExit("M5 directed smoke identity mismatch")
    if root.exists():
        raise SystemExit("M5 output directory already exists")
    px4_package_path = command_output(["rospack", "find", "px4"])
    if px4_package_path == "unavailable":
        raise SystemExit(
            "PX4 ROS package unavailable; source the official PX4 "
            "Tools/setup_gazebo.bash before M5 smoke"
        )

    git_head = command_output(["git", "-C", str(repository), "rev-parse", "HEAD"])
    dirty_paths = command_output(
        ["git", "-C", str(repository), "status", "--porcelain"]
    ).splitlines()
    provenance = {
        "git_head": git_head,
        "package_source_sha256": package_source_sha256(package),
        "px4_package_path": px4_package_path,
        "dirty_paths": dirty_paths,
        "environment": environment_identity(),
        "scenario_file_sha256": sha256_file(scenario_file),
        "started_wall_time": time.time(),
    }
    root.mkdir(parents=True)
    trials = []
    for index, scenario_id in enumerate(EXPECTED_SCENARIOS, 1):
        result_path = root / "{:02d}_{}.json".format(index, scenario_id)
        log_path = root / "{:02d}_{}.log".format(index, scenario_id)
        launch_command = [
            "roslaunch",
            "aerial_traversability",
            "m5_smoke.launch",
            "scenario:={}".format(scenario_id),
            "output_file:={}".format(result_path),
            "gui:={}".format("true" if arguments.gui else "false"),
            "rviz_enable:={}".format("true" if arguments.rviz else "false"),
        ]
        started = time.monotonic()
        exit_code, timed_out = run_trial(
            launch_command, log_path, timeout=float(config["timeout"]) + 30.0
        )
        result = (
            json.loads(result_path.read_text(encoding="utf-8"))
            if result_path.is_file()
            else None
        )
        accepted = bool(
            not timed_out
            and result is not None
            and result.get("scenario_id") == scenario_id
            and result.get("terminal_state") == "PASSED"
        )
        trials.append(
            {
                "scenario_id": scenario_id,
                "accepted": accepted,
                "exit_code": exit_code,
                "timed_out": timed_out,
                "launch_command": launch_command,
                "elapsed_wall_time": time.monotonic() - started,
                "result_file": result_path.name,
                "log_file": log_path.name,
                "result": result,
            }
        )

    passed_count = sum(item["accepted"] for item in trials)
    summary = {
        "state": "PASSED" if passed_count == 4 else "FAILED",
        "trial_count": 4,
        "passed_count": passed_count,
        "trials": trials,
        "provenance": provenance,
    }
    write_json(root / "summary.json", summary)
    manifest = {
        "accepted": passed_count == 4,
        "expected_scenarios": list(EXPECTED_SCENARIOS),
        "provenance": provenance,
        "artifact_sha256": artifact_hashes(root),
    }
    write_json(root / "manifest.json", manifest)
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if passed_count == 4 else 2


if __name__ == "__main__":
    sys.exit(main())
