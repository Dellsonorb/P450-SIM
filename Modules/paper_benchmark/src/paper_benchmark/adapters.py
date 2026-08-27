"""Controlled adapters for four frozen methods and the isolated RBP baseline."""

from __future__ import annotations

import math
import json
import os
import pathlib
import subprocess
from dataclasses import dataclass, field
from typing import Any, Dict, Mapping, Tuple

from .provenance import git_identity, sha256_file, source_tree_hash

import yaml


TASK_AWARE_SOURCE_ROOTS = (
    "Modules/system_baseline_freeze",
    "Modules/task_aware_approach",
    "Modules/aerial_traversability",
    "Modules/ground_aerial_benchmark",
    "Modules/aerial_ground_bridge",
    "Modules/brick_aerial_perception",
    "Simulator/gazebo_simulator",
    "Modules/uav_control",
)


class AdapterError(RuntimeError):
    """Raised before launch when an adapter contract cannot be satisfied."""


@dataclass(frozen=True)
class ProcessSpec:
    name: str
    command: Tuple[str, ...]
    environment: Mapping[str, str] = field(default_factory=dict)
    runtime_identity: Mapping[str, Any] = field(default_factory=dict)
    task_timeout: float = 600.0


@dataclass(frozen=True)
class TerminalContract:
    result_path: str
    acceptance_path: str
    minimum_lift: float
    complete_exit_codes: Tuple[int, ...] = (0, 1)


class FrozenAdapter:
    method = ""
    adapter_name = ""
    candidate_policy = ""
    dynamic_demo_validated = False
    required_nodes = frozenset()

    def validate(self, scenario: Mapping[str, Any]) -> None:
        method = (scenario.get("task") or {}).get("method")
        if method != self.method:
            raise AdapterError(
                f"scenario method {method!r} does not match adapter {self.method!r}")

    def build_command(self, repo_root: pathlib.Path, trial_dir: pathlib.Path,
                      gui: bool) -> ProcessSpec:
        del repo_root, trial_dir, gui
        raise AdapterError(
            f"{self.method} is defined but not dynamically validated in S1 phase 1")

    def terminal_contract(self) -> TerminalContract:
        return TerminalContract("raw/result.json", "raw/acceptance.json", 0.10)

    def validate_runtime_evidence(self, scenario: Mapping[str, Any],
                                  trial_dir: pathlib.Path) -> Mapping[str, Any]:
        del scenario, trial_dir
        return {"complete": True, "kind": "adapter_not_dynamically_validated"}


class TaskAwareAdapter(FrozenAdapter):
    method = "task_aware"
    adapter_name = "task_aware"
    candidate_policy = "m4_multi_candidate"
    dynamic_demo_validated = True
    required_nodes = frozenset({
        "/gazebo", "/uav1/mavros", "/m1_aerial_brick_pose",
        "/m5_aerial_traversability", "/task_aware_approach", "/move_base",
        "/brick_pick_node", "/robot_state_publisher",
    })

    _BRICK_POSE = (1.30, 0.00, 0.0575, 0.00)
    _VIEW_WORLD = (1.30, 1.80, 1.26, -1.350796)
    _VIEW_COMMAND = (0.00, 0.00, 1.05, -1.350796)
    _VIEWPOINTS = (
        ("north_center",
         (1.30, 1.80, 1.26, -1.3507963267948966),
         (0.00, 0.00, 1.05, -1.3507963267948966)),
        ("north_east",
         (1.95, 1.70, 1.26, -1.7159977765830698),
         (0.65, -0.10, 1.05, -1.7159977765830698)),
        ("corridor_east",
         (4.35, 0.00, 1.26, math.pi),
         (3.05, -1.80, 1.05, math.pi)),
    )
    _HISTORY_ANCHOR = "119926c8"
    _DEFAULT_RUNTIME_ROOT = pathlib.Path(".external/frozen-runtime")
    _EXTERNAL_COMPONENTS = {
        "px4": (
            "P450_PX4_ROOT", pathlib.Path(".external/px4"),
            pathlib.Path("build/amovlab_sitl_default/bin/px4")),
        "prometheus": (
            "P450_PROMETHEUS_ROOT", pathlib.Path("."),
            pathlib.Path("devel/setup.bash")),
        "p450_sensors_overlay": (
            "P450_SENSOR_OVERLAY_ROOT", pathlib.Path("."),
            pathlib.Path("devel/setup.bash")),
        "ground_authority": (
            "P450_GROUND_AUTHORITY", pathlib.Path("Ground"),
            None),
        "ground_noetic_source": (
            "P450_GROUND_NOETIC_SOURCE",
            pathlib.Path("Ground"), None),
    }
    _FIXED_NETWORK_PORTS = (
        {"protocol": "tcp", "port": 4560, "role": "PX4_Gazebo_simulator"},
        {"protocol": "udp", "port": 14540, "role": "MAVROS_local"},
        {"protocol": "udp", "port": 14560, "role": "Gazebo_MAVLink"},
        {"protocol": "udp", "port": 14580, "role": "PX4_offboard_local"},
        {"protocol": "udp", "port": 18570, "role": "PX4_GCS_local"},
        {"protocol": "udp", "port": 14280, "role": "PX4_payload_local"},
        {"protocol": "udp", "port": 13030, "role": "PX4_gimbal_local"},
    )

    @staticmethod
    def _equal_vector(actual, expected):
        return (isinstance(actual, list) and len(actual) == len(expected) and
                all(math.isclose(float(left), right, rel_tol=0.0, abs_tol=1e-9)
                    for left, right in zip(actual, expected)))

    def validate(self, scenario: Mapping[str, Any]) -> None:
        super().validate(scenario)
        environment = scenario.get("environment") or {}
        perception = scenario.get("perception") or {}
        viewpoints = perception.get("viewpoints") or []
        brick = environment.get("brick") or {}
        viewpoint_contract = [
            (item.get("id"), item.get("world_pose"), item.get("command_pose"))
            for item in viewpoints if isinstance(item, Mapping)]
        compatible = (
            scenario.get("id") == "clear_nominal_side_up" and
            environment.get("type") == "clear" and
            environment.get("obstacles") == [] and
            self._equal_vector(brick.get("pose"), self._BRICK_POSE) and
            len(viewpoint_contract) == len(self._VIEWPOINTS) and
            all(actual[0] == expected[0] and
                self._equal_vector(actual[1], expected[1]) and
                self._equal_vector(actual[2], expected[2])
                for actual, expected in zip(
                    viewpoint_contract, self._VIEWPOINTS)))
        if not compatible:
            raise AdapterError(
                "S1 task_aware dynamic demo requires the frozen demo geometry")

    @staticmethod
    def _read_mapping(path: pathlib.Path, loader) -> Mapping[str, Any]:
        try:
            payload = loader(path.read_text(encoding="utf-8"))
        except (OSError, ValueError, yaml.YAMLError, json.JSONDecodeError) as exc:
            raise AdapterError(
                f"runtime scenario evidence is invalid: {path}: {exc}") from exc
        if not isinstance(payload, Mapping):
            raise AdapterError(
                f"runtime scenario evidence is not a mapping: {path}")
        return payload

    def validate_runtime_evidence(self, scenario: Mapping[str, Any],
                                  trial_dir: pathlib.Path) -> Mapping[str, Any]:
        raw = pathlib.Path(trial_dir) / "raw"
        rendered_scenario = self._read_mapping(
            raw / "scenario.yaml", yaml.safe_load)
        rendered_aerial = self._read_mapping(
            raw / "aerial-scenario.yaml", yaml.safe_load)
        rendered_viewpoints = self._read_mapping(
            raw / "viewpoint.yaml", yaml.safe_load)
        render_audit = self._read_mapping(
            raw / "render.json", json.loads)
        m5_audit = self._read_mapping(
            raw / "m5-audit.json", json.loads)

        expected_views = scenario["perception"]["viewpoints"]
        expected_ids = [item["id"] for item in expected_views]
        expected_world = [item["world_pose"] for item in expected_views]
        expected_command = [item["command_pose"] for item in expected_views]
        actual_viewpoints = rendered_viewpoints.get("viewpoints")
        if not isinstance(actual_viewpoints, list):
            actual_viewpoints = []
        actual_ids = [item.get("id") for item in actual_viewpoints
                      if isinstance(item, Mapping)]
        actual_command = [
            list(item.get("position") or []) + [item.get("yaw")]
            for item in actual_viewpoints if isinstance(item, Mapping)]
        snapshots = m5_audit.get("view_snapshots")
        completed = set(snapshots) if isinstance(snapshots, Mapping) else set()
        checks = {
            "scenario_id": (
                rendered_scenario.get("id") == scenario["id"] and
                rendered_aerial.get("scenario_id") == scenario["id"] and
                render_audit.get("scenario_id") == scenario["id"]),
            "brick_pose": (
                self._equal_vector(rendered_scenario.get("brick_pose"),
                                   scenario["environment"]["brick"]["pose"]) and
                self._equal_vector(render_audit.get("brick_pose"),
                                   scenario["environment"]["brick"]["pose"])),
            "obstacles": rendered_scenario.get("obstacles") == [],
            "viewpoint_ids": (
                actual_ids == expected_ids and
                render_audit.get("viewpoint_ids") == expected_ids),
            "viewpoint_commands": (
                len(actual_command) == len(expected_command) and
                all(self._equal_vector(actual, expected)
                    for actual, expected in zip(
                        actual_command, expected_command))),
            "viewpoint_world_poses": (
                isinstance(render_audit.get("viewpoint_world_poses"), list) and
                len(render_audit["viewpoint_world_poses"]) == len(expected_world) and
                all(self._equal_vector(actual, expected)
                    for actual, expected in zip(
                        render_audit["viewpoint_world_poses"], expected_world))),
            "m5_snapshots": completed == set(expected_ids),
        }
        if not all(checks.values()):
            failed = ", ".join(
                key for key, value in checks.items() if not value)
            raise AdapterError(
                f"runtime scenario evidence does not match hashed scenario: {failed}")
        return {
            "complete": True,
            "scenario_id": scenario["id"],
            "viewpoint_ids": expected_ids,
            "checks": checks,
        }

    @staticmethod
    def _runner(root: pathlib.Path) -> pathlib.Path:
        return (root / "Modules" / "system_baseline_freeze" / "scripts" /
                "run_baseline_smoke.bash")

    @classmethod
    def _has_git_repository(cls, root: pathlib.Path) -> bool:
        return subprocess.run(
            ("git", "-C", str(root), "rev-parse", "--git-dir"),
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            check=False).returncode == 0

    @classmethod
    def _has_history_anchor(cls, root: pathlib.Path) -> bool:
        return subprocess.run(
            ("git", "-C", str(root), "cat-file", "-e",
             f"{cls._HISTORY_ANCHOR}^{{commit}}"),
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            check=False).returncode == 0

    @classmethod
    def _runtime_root(cls, publication_root: pathlib.Path):
        publication_root = publication_root.resolve()
        publication_runner = cls._runner(publication_root)
        is_git = cls._has_git_repository(publication_root)
        if publication_runner.is_file():
            identity = ({"root": str(publication_root),
                         "required_history_anchor": cls._HISTORY_ANCHOR,
                         "history_anchor_present": (
                             is_git and cls._has_history_anchor(publication_root)),
                         "source_equivalent": True,
                         "publication_snapshot": False})
            if is_git:
                identity.update(git_identity(publication_root))
            return publication_root, identity

        configured = os.environ.get("P450_FROZEN_RUNTIME_ROOT")
        candidates = []
        if configured:
            configured_path = pathlib.Path(configured).expanduser()
            if not configured_path.is_absolute():
                configured_path = publication_root / configured_path
            candidates.append(configured_path)
        candidates.append(publication_root / cls._DEFAULT_RUNTIME_ROOT)
        publication_package = publication_root / "Modules/system_baseline_freeze"
        publication_hash = source_tree_hash(publication_package)
        errors = []
        for candidate in candidates:
            candidate = candidate.resolve()
            runner = cls._runner(candidate)
            if not runner.is_file() or not runner.stat().st_mode & 0o111:
                errors.append(f"{candidate}: runner unavailable")
                continue
            if not cls._has_history_anchor(candidate):
                errors.append(f"{candidate}: missing history anchor")
                continue
            identity = git_identity(candidate)
            if not identity["clean"]:
                errors.append(f"{candidate}: dirty runtime worktree")
                continue
            try:
                source_roots = cls._source_roots_identity(
                    publication_root, candidate)
            except AdapterError as exc:
                errors.append(f"{candidate}: {exc}")
                continue
            runtime_hash = source_roots[
                "Modules/system_baseline_freeze"]["runtime_sha256"]
            identity.update({
                "required_history_anchor": cls._HISTORY_ANCHOR,
                "publication_source_sha256": publication_hash,
                "runtime_source_sha256": runtime_hash,
                "source_equivalent": True,
                "publication_snapshot": True,
                "source_roots": source_roots,
            })
            return candidate, identity
        raise AdapterError(
            "no clean, history-complete, source-equivalent frozen runtime; "
            "set P450_FROZEN_RUNTIME_ROOT: " +
            "; ".join(errors))

    @classmethod
    def _source_roots_identity(cls, publication_root: pathlib.Path,
                               runtime_root: pathlib.Path):
        identities = {}
        for relative in TASK_AWARE_SOURCE_ROOTS:
            publication = publication_root / relative
            runtime = runtime_root / relative
            if not publication.is_dir() or not runtime.is_dir():
                raise AdapterError(f"required source root unavailable: {relative}")
            publication_hash = source_tree_hash(publication)
            runtime_hash = source_tree_hash(runtime)
            equivalent = publication_hash == runtime_hash
            if not equivalent:
                raise AdapterError(f"source root mismatch: {relative}")
            identities[relative] = {
                "publication_sha256": publication_hash,
                "runtime_sha256": runtime_hash,
                "equivalent": equivalent,
            }
        return identities

    @classmethod
    def _external_component_identity(cls, repo_root: pathlib.Path):
        identities = {}
        for name, (environment_name, default_root, artifact) in (
                cls._EXTERNAL_COMPONENTS.items()):
            configured = os.environ.get(environment_name)
            root = pathlib.Path(configured).expanduser() if configured else (
                pathlib.Path(repo_root) / default_root)
            if not root.is_absolute():
                root = pathlib.Path(repo_root) / root
            root = root.resolve()
            bundled_ground = (
                name in ("ground_authority", "ground_noetic_source") and
                root == (pathlib.Path(repo_root) / "Ground").resolve())
            if bundled_ground:
                lock_path = pathlib.Path(repo_root) / "manifests/source-lock.json"
                try:
                    lock = json.loads(lock_path.read_text(encoding="utf-8"))
                    ground = lock["ground"]
                except (OSError, KeyError, json.JSONDecodeError) as exc:
                    raise AdapterError(
                        f"bundled Ground source lock is invalid: {exc}") from exc
                authority = name == "ground_authority"
                identities[name] = {
                    "root": str(root),
                    "head": ground[
                        "local_authority_commit" if authority else "commit"],
                    "tree": ground[
                        "local_authority_tree" if authority else "tree"],
                    "clean": True,
                    "dirty_paths": [],
                    "bundled_snapshot": True,
                    "runtime_input": not authority,
                    "selected_source_sha256": ground["selected_source_sha256"],
                }
                continue
            if not root.is_dir() or not cls._has_git_repository(root):
                raise AdapterError(
                    f"external runtime component unavailable: {name}; "
                    f"set {environment_name} (checked {root})")
            identity = git_identity(root)
            if artifact is not None:
                artifact_path = root / artifact
                if not artifact_path.is_file():
                    raise AdapterError(
                        f"external runtime artifact unavailable: {artifact_path}")
                identity["runtime_artifact"] = {
                    "path": str(artifact_path),
                    "sha256": sha256_file(artifact_path),
                    "size": artifact_path.stat().st_size,
                }
            identities[name] = identity
        return identities

    def build_command(self, repo_root: pathlib.Path, trial_dir: pathlib.Path,
                      gui: bool) -> ProcessSpec:
        runtime_root, runtime_identity = self._runtime_root(pathlib.Path(repo_root))
        runtime_identity = dict(runtime_identity)
        if "source_roots" not in runtime_identity:
            if self._has_git_repository(repo_root):
                runtime_identity["source_roots"] = self._source_roots_identity(
                    pathlib.Path(repo_root), runtime_root)
            else:
                runtime_identity["source_roots"] = {}
        runtime_identity["external_components"] = (
            self._external_component_identity(pathlib.Path(repo_root)))
        runtime_identity["fixed_network_ports"] = [
            dict(item) for item in self._FIXED_NETWORK_PORTS]
        runtime_identity["required_source_roots"] = list(
            TASK_AWARE_SOURCE_ROOTS)
        runtime_identity["required_external_components"] = sorted(
            self._EXTERNAL_COMPONENTS)
        runner = self._runner(runtime_root)
        if not runner.is_file() or not runner.stat().st_mode & 0o111:
            raise AdapterError(f"frozen runner is unavailable or not executable: {runner}")
        return ProcessSpec(
            name="task_aware_frozen_baseline",
            command=(
                str(runner), "--scenario-id", "clear_nominal_side_up",
                "--run-dir", str(pathlib.Path(trial_dir) / "raw"),
                f"--gui={'true' if gui else 'false'}"),
            runtime_identity=runtime_identity,
            task_timeout=620.0)


class InternalFrozenAdapter(TaskAwareAdapter):
    """Current-tree composition of frozen modules for the other baselines."""

    dynamic_demo_validated = True
    _INTERNAL_SOURCE_ROOTS = (
        "Modules/paper_benchmark",
        "Modules/system_baseline_freeze",
        "Modules/ground_aerial_benchmark",
        "Modules/aerial_ground_bridge",
        "Modules/brick_aerial_perception",
        "Simulator/gazebo_simulator",
        "Modules/uav_control",
    )

    @staticmethod
    def _runner(root: pathlib.Path) -> pathlib.Path:
        return (root / "Modules" / "paper_benchmark" / "scripts" /
                "run_internal_baseline.bash")

    def _source_roots(self):
        roots = list(self._INTERNAL_SOURCE_ROOTS)
        if self.method == "aerial_bev":
            roots.extend((
                "Modules/aerial_traversability",
                "Modules/task_aware_approach",
            ))
        if self.method == "rbp":
            roots.append("Modules/baselines/irm_base_placement")
        return tuple(roots)

    def build_command(self, repo_root: pathlib.Path, trial_dir: pathlib.Path,
                      gui: bool) -> ProcessSpec:
        repo_root = pathlib.Path(repo_root).resolve()
        runner = self._runner(repo_root)
        if not runner.is_file() or not runner.stat().st_mode & 0o111:
            raise AdapterError(
                "internal baseline runner is unavailable or not executable: " +
                str(runner))
        repository = git_identity(repo_root)
        source_roots = {}
        for relative in self._source_roots():
            source = repo_root / relative
            if not source.is_dir():
                raise AdapterError("required source root unavailable: " + relative)
            digest = source_tree_hash(source)
            source_roots[relative] = {
                "publication_sha256": digest,
                "runtime_sha256": digest,
                "equivalent": True,
            }
        runtime_identity = dict(repository)
        runtime_identity.update({
            "benchmark_method": self.method,
            "publication_snapshot": False,
            "source_equivalent": True,
            "source_roots": source_roots,
            "required_source_roots": list(self._source_roots()),
            "external_components": self._external_component_identity(repo_root),
            "required_external_components": sorted(self._EXTERNAL_COMPONENTS),
            "fixed_network_ports": (
                [] if self.method == "ground_only" else
                [dict(item) for item in self._FIXED_NETWORK_PORTS]),
        })
        return ProcessSpec(
            name=self.method + "_frozen_baseline",
            command=(
                str(runner), "--method", self.method,
                "--scenario-id", "clear_nominal_side_up",
                "--run-dir", str(pathlib.Path(trial_dir) / "raw"),
                "--gui=" + ("true" if gui else "false"),
            ),
            runtime_identity=runtime_identity,
            task_timeout=620.0,
        )

    def validate_runtime_evidence(self, scenario: Mapping[str, Any],
                                  trial_dir: pathlib.Path) -> Mapping[str, Any]:
        raw = pathlib.Path(trial_dir) / "raw"
        rendered = self._read_mapping(raw / "scenario.yaml", yaml.safe_load)
        render_audit = self._read_mapping(raw / "render.json", json.loads)
        result = self._read_mapping(raw / "result.json", json.loads)
        expected_brick = scenario["environment"]["brick"]["pose"]
        expected_views = scenario["perception"]["viewpoints"]
        expected_ids = [item["id"] for item in expected_views]
        checks = {
            "scenario_id": (
                rendered.get("id") == scenario["id"] and
                render_audit.get("scenario_id") == scenario["id"]),
            "brick_pose": (
                self._equal_vector(rendered.get("brick_pose"), expected_brick) and
                self._equal_vector(render_audit.get("brick_pose"), expected_brick)),
            "obstacles": rendered.get("obstacles") == [],
            "viewpoint_ids": render_audit.get("viewpoint_ids") == expected_ids,
            "method": result.get("benchmark_method") == self.method,
            "candidate_policy": (
                (result.get("method_runtime_audit") or {}).get(
                    "candidate_policy") == self.candidate_policy),
        }
        if self.method == "ground_only":
            checks["source_contract"] = (
                (result.get("ground_discovery_status") or {}).get("state") ==
                "FOUND")
        elif self.method == "pose_only_uav":
            sequence = result.get("viewpoint_sequence_status") or {}
            checks["source_contract"] = (
                sequence.get("ready") is True and
                sequence.get("completed_viewpoints") == expected_ids)
        else:
            m5_audit = self._read_mapping(raw / "m5-audit.json", json.loads)
            snapshots = m5_audit.get("view_snapshots") or {}
            checks["source_contract"] = (
                set(snapshots) == set(expected_ids) and
                isinstance(result.get("aerial_bev_evidence"), Mapping))
        if not all(checks.values()):
            failed = ", ".join(key for key, value in checks.items() if not value)
            raise AdapterError(
                "runtime scenario evidence does not match hashed scenario: " +
                failed)
        return {"complete": True, "scenario_id": scenario["id"],
                "method": self.method, "checks": checks}


class GroundOnlyAdapter(InternalFrozenAdapter):
    method = "ground_only"
    adapter_name = "ground_only"
    candidate_policy = "ground_initial_discovery"
    required_nodes = frozenset({
        "/gazebo", "/initial_discovery", "/move_group",
        "/robot_state_publisher",
    })


class PoseOnlyUavAdapter(InternalFrozenAdapter):
    method = "pose_only_uav"
    adapter_name = "pose_only_uav"
    candidate_policy = "pose_only_single_candidate"
    required_nodes = frozenset({
        "/gazebo", "/uav1/mavros", "/m1_aerial_brick_pose",
        "/move_base", "/brick_pick_node", "/robot_state_publisher",
    })


class AerialBevAdapter(InternalFrozenAdapter):
    method = "aerial_bev"
    adapter_name = "aerial_bev_single_candidate"
    candidate_policy = "pose_only_single_candidate"
    required_nodes = frozenset({
        "/gazebo", "/uav1/mavros", "/m1_aerial_brick_pose",
        "/m5_aerial_traversability", "/paper_aerial_bev_gate", "/move_base",
        "/brick_pick_node", "/robot_state_publisher",
    })


class RbpAdapter(InternalFrozenAdapter):
    method = "rbp"
    adapter_name = "reachability_based_base_placement"
    candidate_policy = "sampled_reachability_ik"
    required_nodes = frozenset({
        "/gazebo", "/uav1/mavros", "/m1_aerial_brick_pose",
        "/rbp_base_placement", "/move_base", "/brick_pick_node",
        "/robot_state_publisher",
    })

    _SCENARIOS = {
        "clear_nominal_side_up": {
            "brick": [1.30, 0.00, 0.0575, 0.00],
            "obstacles": [],
        },
        "rbp_side_obstacle_side_up": {
            "brick": [1.80, 0.00, 0.0575, 0.00],
            "obstacles": [{
                "id": "rbp_direct_blocker", "role": "traversal",
                "geometry": "box", "pose": [1.25, 0.45, 0.35, 0.00],
                "size": [0.18, 0.20, 0.70],
            }],
        },
    }

    def validate(self, scenario: Mapping[str, Any]) -> None:
        FrozenAdapter.validate(self, scenario)
        expected = self._SCENARIOS.get(scenario.get("id"))
        environment = scenario.get("environment") or {}
        brick = environment.get("brick") or {}
        if (expected is None or
                not self._equal_vector(brick.get("pose"), expected["brick"]) or
                environment.get("obstacles") != expected["obstacles"]):
            raise AdapterError(
                "RBP smoke requires one of the two fixed RBP geometries")

    def build_command(self, repo_root: pathlib.Path, trial_dir: pathlib.Path,
                      gui: bool) -> ProcessSpec:
        specification = super().build_command(repo_root, trial_dir, gui)
        scenario_id = "clear_nominal_side_up"
        scenario_path = pathlib.Path(trial_dir) / "scenario.yaml"
        if scenario_path.is_file():
            try:
                document = yaml.safe_load(scenario_path.read_text(
                    encoding="utf-8"))
                scenario_id = str(document["id"])
            except (OSError, KeyError, TypeError, yaml.YAMLError) as exc:
                raise AdapterError("cannot bind RBP runner scenario") from exc
        command = list(specification.command)
        command[command.index("--scenario-id") + 1] = scenario_id
        return ProcessSpec(
            specification.name, tuple(command), specification.environment,
            specification.runtime_identity, specification.task_timeout)

    def validate_runtime_evidence(self, scenario: Mapping[str, Any],
                                  trial_dir: pathlib.Path) -> Mapping[str, Any]:
        raw = pathlib.Path(trial_dir) / "raw"
        rendered = self._read_mapping(raw / "scenario.yaml", yaml.safe_load)
        render_audit = self._read_mapping(raw / "render.json", json.loads)
        result = self._read_mapping(raw / "result.json", json.loads)
        expected_obstacles = [{
            "model": item["id"], "role": item["role"],
            "pose": item["pose"], "size": item["size"],
        } for item in scenario["environment"]["obstacles"]]
        approach = result.get("approach_status") or {}
        selected = approach.get("selected_candidate") or {}
        checks = {
            "scenario_id": (
                rendered.get("id") == scenario["id"] and
                render_audit.get("scenario_id") == scenario["id"]),
            "brick_pose": self._equal_vector(
                rendered.get("brick_pose"),
                scenario["environment"]["brick"]["pose"]),
            "obstacles": rendered.get("obstacles") == expected_obstacles,
            "method": result.get("benchmark_method") == "rbp",
            "candidate_policy": (
                (result.get("method_runtime_audit") or {}).get(
                    "candidate_policy") == "sampled_reachability_ik"),
            "rbp_selected": (
                approach.get("baseline") == "rbp" and
                isinstance(selected.get("id"), str) and
                int(approach.get("candidate_count", 0)) > 1),
        }
        if scenario["id"] == "rbp_side_obstacle_side_up":
            checks["physical_obstacle_audited"] = (
                (result.get("traversal_obstacle_audit") or {}).get(
                    "costmap_observed") is True)
            checks["unsafe_candidate_rejected"] = any(
                str(item.get("rejection_reason", "")).startswith(
                    ("GOAL_", "PATH_", "PLAN_"))
                for item in approach.get("candidates", []))
        if not all(checks.values()):
            failed = ", ".join(key for key, value in checks.items() if not value)
            raise AdapterError(
                "RBP runtime evidence does not match hashed scenario: " + failed)
        return {"complete": True, "scenario_id": scenario["id"],
                "method": "rbp", "checks": checks}


class AdapterRegistry:
    def __init__(self):
        adapters = (
            GroundOnlyAdapter(), PoseOnlyUavAdapter(), AerialBevAdapter(),
            RbpAdapter(), TaskAwareAdapter())
        self._adapters: Dict[str, FrozenAdapter] = {
            adapter.method: adapter for adapter in adapters}

    @property
    def methods(self):
        return tuple(sorted(self._adapters))

    def resolve(self, method: str) -> FrozenAdapter:
        try:
            return self._adapters[method]
        except KeyError as exc:
            raise AdapterError(f"unknown benchmark method: {method}") from exc
