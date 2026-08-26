#!/usr/bin/env python3
import json
import pathlib
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import yaml

import paper_benchmark.runner as runner_module
from paper_benchmark.adapters import ProcessSpec, TaskAwareAdapter
from paper_benchmark.runner import (
    TrialConfig,
    extract_aerial_map_metrics,
    graph_ready,
    resolve_trial_directory,
    run_trial,
    validate_trial,
    validate_provenance_bundle,
)

from test_schema import valid_baselines, valid_scenario


FIXTURE = pathlib.Path(__file__).parent / "fixtures" / "fixture_baseline.py"


class FixtureAdapter(TaskAwareAdapter):
    def __init__(self, fixture_mode="success"):
        self.fixture_mode = fixture_mode

    def build_command(self, repo_root, trial_dir, gui):
        del repo_root, gui
        return ProcessSpec(
            name="fixture_baseline",
            command=(sys.executable, str(FIXTURE), str(trial_dir / "raw"),
                     self.fixture_mode),
            task_timeout=3.0)

    def validate_runtime_evidence(self, scenario, trial_dir):
        del scenario, trial_dir
        return {"complete": True, "kind": "fixture"}


def initialize_repo(root):
    subprocess.run(["git", "init", "-q", str(root)], check=True)
    subprocess.run(["git", "-C", str(root), "config", "user.email",
                    "test@example.com"], check=True)
    subprocess.run(["git", "-C", str(root), "config", "user.name", "Test"],
                   check=True)
    (root / "tracked.txt").write_text("frozen\n")
    subprocess.run(["git", "-C", str(root), "add", "tracked.txt"], check=True)
    subprocess.run(["git", "-C", str(root), "commit", "-qm", "initial"],
                   check=True)


class RunnerTest(unittest.TestCase):
    def test_external_artifact_root_requires_safe_relative_trial_path(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.assertEqual(
                (root / "paper" / "trial-01").resolve(),
                resolve_trial_directory(
                    pathlib.Path("paper/trial-01"), root),
            )
            for unsafe in (pathlib.Path("/tmp/trial"), pathlib.Path("../trial")):
                with self.assertRaises(ValueError):
                    resolve_trial_directory(unsafe, root)

    @staticmethod
    def _bound_tcp_socket():
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("0.0.0.0", 0))
        return listener, int(listener.getsockname()[1])

    def test_port_release_waits_for_transient_unavailability(self):
        listener, port = self._bound_tcp_socket()
        released = threading.Event()

        def release():
            time.sleep(0.12)
            listener.close()
            released.set()

        worker = threading.Thread(target=release)
        worker.start()
        try:
            audit = runner_module.wait_for_port_release(({
                "protocol": "tcp", "port": port, "role": "transient",
            },), timeout=1.0, poll_interval=0.02)
            self.assertTrue(audit["complete"])
            self.assertTrue(released.is_set())
            self.assertGreater(audit["probe_count"], 1)
            self.assertTrue(audit["ports"][0]["available"])
        finally:
            listener.close()
            worker.join(timeout=1.0)

    def test_port_release_fails_closed_at_deadline(self):
        listener, port = self._bound_tcp_socket()
        try:
            started = time.monotonic()
            audit = runner_module.wait_for_port_release(({
                "protocol": "tcp", "port": port, "role": "persistent",
            },), timeout=0.08, poll_interval=0.01)
            self.assertFalse(audit["complete"])
            self.assertFalse(audit["ports"][0]["available"])
            self.assertGreaterEqual(audit["elapsed"], 0.07)
            self.assertLess(time.monotonic() - started, 0.5)
        finally:
            listener.close()

    def test_provenance_bundle_binds_runtime_sources_environment_and_versions(self):
        roots = {
            relative: {"publication_sha256": "a", "runtime_sha256": "a",
                       "equivalent": True}
            for relative in (
                "Modules/system_baseline_freeze",
                "Modules/task_aware_approach",
                "Modules/aerial_traversability",
                "Modules/ground_aerial_benchmark",
                "Modules/aerial_ground_bridge",
                "Modules/brick_aerial_perception",
                "Simulator/gazebo_simulator",
                "Modules/uav_control",
            )
        }
        components = {
            name: {"head": head, "tree": "tree", "dirty_paths": []}
            for name, head in {
                "px4": "px4-head", "prometheus": "prom-head",
                "p450_sensors_overlay": "sensor-head",
                "ground_authority": "ground-head",
                "ground_noetic_source": "overlay-head",
            }.items()
        }
        for name in ("px4", "prometheus", "p450_sensors_overlay"):
            components[name]["runtime_artifact"] = {
                "sha256": "binary", "size": 1, "path": "/" + name}
        runtime = {
            "head": "runtime-head", "source_roots": roots,
            "external_components": components,
        }
        raw = {
            "scenario_id": "clear_nominal_side_up",
            "git_head": "runtime-head",
            "ground_authority_commit": "ground-head",
            "ground_commit": "overlay-head",
            "p450_source_sha256": "p450-source",
            "ros_distro": "noetic", "gazebo_version": "11.15.1",
            "moveit_version": "1.1.16",
        }
        child = {
            "ros_master_uri": "http://127.0.0.1:41000",
            "gazebo_master_uri": "http://127.0.0.1:41001",
            "child_environment": {
                "ROS_MASTER_URI": "http://127.0.0.1:41000",
                "GAZEBO_MASTER_URI": "http://127.0.0.1:41001",
            },
        }
        process_snapshot = [{
            "pid": 20, "process_group": 20, "command": ["roslaunch"],
            "environment": {
                "ROS_MASTER_URI": "http://127.0.0.1:41000",
                "GAZEBO_MASTER_URI": "http://127.0.0.1:41001",
            },
        }]
        audit = validate_provenance_bundle(
            "clear_nominal_side_up", runtime, raw, child,
            {"ROS_MASTER_URI": "http://127.0.0.1:41000",
             "GAZEBO_MASTER_URI": "http://127.0.0.1:41001"},
            process_snapshot)
        self.assertTrue(audit["complete"])
        raw["git_head"] = "wrong"
        self.assertFalse(validate_provenance_bundle(
            "clear_nominal_side_up", runtime, raw, child,
            {"ROS_MASTER_URI": "http://127.0.0.1:41000",
             "GAZEBO_MASTER_URI": "http://127.0.0.1:41001"},
            process_snapshot)["complete"])
    def test_ros_graph_readiness_requires_full_frozen_stack(self):
        partial = {"/gazebo", "/rosout", "/brick_stability_gate"}
        self.assertFalse(graph_ready(partial))
        complete = partial | {
            "/uav1/mavros", "/m1_aerial_brick_pose",
            "/m5_aerial_traversability", "/task_aware_approach",
            "/move_base", "/brick_pick_node", "/robot_state_publisher",
        }
        self.assertTrue(graph_ready(complete))

    def test_ros_graph_readiness_uses_adapter_specific_contract(self):
        required = frozenset({"/gazebo", "/move_base", "/initial_discovery"})
        self.assertTrue(graph_ready(required | {"/rosout"}, required))
        self.assertFalse(graph_ready({"/gazebo", "/move_base"}, required))

    def test_latest_multiview_map_is_normalized(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "m5.json"
            path.write_text(json.dumps({"view_snapshots": {
                "first": {"stamp_ns": 10, "width": 10, "height": 10,
                          "free_count": 20, "occupied_count": 10,
                          "unknown_count": 70},
                "last": {"stamp_ns": 20, "width": 10, "height": 10,
                         "free_count": 60, "occupied_count": 10,
                         "unknown_count": 30},
            }}))
            metrics = extract_aerial_map_metrics(path)
            self.assertEqual(metrics, {
                "coverage": 0.7, "free_ratio": 0.6,
                "occupied_ratio": 0.1, "unknown_ratio": 0.3})

    def make_config(self, root, mode="development", valid=True):
        scenario = valid_scenario()
        if not valid:
            scenario["unexpected"] = True
        scenario_path = root / "scenario.yaml"
        baseline_path = root / "baseline.yaml"
        scenario_path.write_text(yaml.safe_dump(scenario))
        baseline_path.write_text(yaml.safe_dump(valid_baselines()))
        subprocess.run(["git", "-C", str(root), "add", "scenario.yaml",
                        "baseline.yaml"], check=True)
        subprocess.run(["git", "-C", str(root), "commit", "-qm", "inputs"],
                       check=True)
        return TrialConfig(
            scenario_path=scenario_path,
            baseline_path=baseline_path,
            trial_dir=root.parent / (root.name + "-trial"),
            repo_root=root,
            mode=mode,
            gui=False,
            startup_timeout=5.0,
            task_timeout=5.0,
            capture_runtime=False,
        )

    def test_validation_has_no_trial_directory_side_effect(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = pathlib.Path(directory) / "repo"
            repo.mkdir()
            initialize_repo(repo)
            config = self.make_config(repo, valid=False)
            with self.assertRaises(Exception):
                validate_trial(config)
            self.assertFalse(config.trial_dir.exists())

    def test_development_trial_succeeds_but_is_non_paper_grade(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = pathlib.Path(directory) / "repo"
            repo.mkdir()
            initialize_repo(repo)
            config = self.make_config(repo, mode="development")
            outcome = run_trial(config, adapter=FixtureAdapter())
            self.assertEqual(outcome.exit_code, 0)
            self.assertEqual(outcome.manifest["metrics"]["trial_status"], "SUCCESS")
            grade = outcome.manifest["execution_grade"]
            self.assertFalse(grade["paper_grade"])
            self.assertIn("development_mode", grade["reasons"])
            processes = outcome.manifest["processes"]
            self.assertEqual([row["name"] for row in processes],
                             ["fixture_baseline"])

    def test_benchmark_owns_private_roscore_and_tears_it_down(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = pathlib.Path(directory) / "repo"
            repo.mkdir()
            initialize_repo(repo)
            config = self.make_config(repo, mode="benchmark")
            outcome = run_trial(config, adapter=FixtureAdapter())
            names = [row["name"] for row in outcome.manifest["processes"]]
            self.assertEqual(names, ["roscore", "fixture_baseline"])
            self.assertTrue(outcome.manifest["teardown"]["clean"])
            self.assertTrue(outcome.manifest["isolation"]["new_ros_master"])
            self.assertNotEqual(
                outcome.manifest["isolation"]["environment"]["ROS_MASTER_URI"],
                "http://localhost:11311")
            self.assertEqual(outcome.exit_code, 0)

    def test_child_failure_still_tears_down_and_is_infrastructure_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = pathlib.Path(directory) / "repo"
            repo.mkdir()
            initialize_repo(repo)
            config = self.make_config(repo, mode="benchmark")
            outcome = run_trial(config, adapter=FixtureAdapter("fail"))
            self.assertNotEqual(outcome.exit_code, 0)
            self.assertTrue(outcome.manifest["teardown"]["clean"])
            self.assertEqual(outcome.manifest["metrics"]["trial_status"],
                             "INFRASTRUCTURE_FAILED")
            self.assertTrue((config.trial_dir / "manifest.json").is_file())
            lifecycle = [json.loads(line)["state"] for line in
                         (config.trial_dir / "lifecycle.jsonl").read_text().splitlines()]
            self.assertIn("FAILED", lifecycle)
            self.assertIn("TEARDOWN", lifecycle)

    def test_complete_scientific_failure_is_not_infrastructure_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            repo = pathlib.Path(directory) / "repo"
            repo.mkdir()
            initialize_repo(repo)
            config = self.make_config(repo, mode="development")
            outcome = run_trial(
                config, adapter=FixtureAdapter("scientific_fail"))
            self.assertEqual(outcome.exit_code, 0)
            self.assertEqual(outcome.manifest["metrics"]["trial_status"],
                             "TASK_FAILED")
            self.assertEqual(
                outcome.manifest["metrics"]["end_to_end"]["failure_stage"],
                "REFINE_FAILED")
            self.assertTrue(
                outcome.manifest["metrics"]["infrastructure"]["complete"])


if __name__ == "__main__":
    unittest.main()
