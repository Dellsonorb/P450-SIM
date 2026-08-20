"""Controlled adapters for the four frozen benchmark methods."""

from __future__ import annotations

import math
import os
import pathlib
import subprocess
from dataclasses import dataclass, field
from typing import Any, Dict, Mapping, Tuple

from .provenance import git_identity, source_tree_hash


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


class FrozenAdapter:
    method = ""
    adapter_name = ""
    candidate_policy = ""
    dynamic_demo_validated = False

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


class GroundOnlyAdapter(FrozenAdapter):
    method = "ground_only"
    adapter_name = "ground_only"
    candidate_policy = "ground_initial_discovery"


class PoseOnlyUavAdapter(FrozenAdapter):
    method = "pose_only_uav"
    adapter_name = "pose_only_uav"
    candidate_policy = "pose_only_single_candidate"


class AerialBevAdapter(FrozenAdapter):
    method = "aerial_bev"
    adapter_name = "aerial_bev_single_candidate"
    candidate_policy = "pose_only_single_candidate"


class TaskAwareAdapter(FrozenAdapter):
    method = "task_aware"
    adapter_name = "task_aware"
    candidate_policy = "m4_multi_candidate"
    dynamic_demo_validated = True

    _BRICK_POSE = (1.30, 0.00, 0.0575, 0.00)
    _VIEW_WORLD = (1.30, 1.80, 1.26, -1.350796)
    _VIEW_COMMAND = (0.00, 0.00, 1.05, -1.350796)
    _HISTORY_ANCHOR = "119926c8"
    _DEFAULT_RUNTIME_ROOT = pathlib.Path(
        "/home/lu/.config/superpowers/worktrees/p450_m4_task_aware/"
        "system-baseline-freeze")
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
        compatible = (
            scenario.get("id") == "clear_nominal_side_up" and
            environment.get("type") == "clear" and
            environment.get("obstacles") == [] and
            self._equal_vector(brick.get("pose"), self._BRICK_POSE) and
            len(viewpoints) == 1 and
            self._equal_vector(viewpoints[0].get("world_pose"), self._VIEW_WORLD) and
            self._equal_vector(viewpoints[0].get("command_pose"), self._VIEW_COMMAND))
        if not compatible:
            raise AdapterError(
                "S1 task_aware dynamic demo requires the frozen demo geometry")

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
        if (publication_runner.is_file() and
                (not is_git or cls._has_history_anchor(publication_root))):
            identity = ({"root": str(publication_root),
                         "required_history_anchor": cls._HISTORY_ANCHOR,
                         "source_equivalent": True,
                         "publication_snapshot": False})
            if is_git:
                identity.update(git_identity(publication_root))
            return publication_root, identity

        configured = os.environ.get("P450_FROZEN_RUNTIME_ROOT")
        candidates = ([pathlib.Path(configured)] if configured else [])
        candidates.append(cls._DEFAULT_RUNTIME_ROOT)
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
            runtime_hash = source_tree_hash(
                candidate / "Modules/system_baseline_freeze")
            if runtime_hash != publication_hash:
                errors.append(f"{candidate}: frozen source hash mismatch")
                continue
            identity.update({
                "required_history_anchor": cls._HISTORY_ANCHOR,
                "publication_source_sha256": publication_hash,
                "runtime_source_sha256": runtime_hash,
                "source_equivalent": True,
                "publication_snapshot": True,
            })
            return candidate, identity
        raise AdapterError(
            "no clean, history-complete, source-equivalent frozen runtime: " +
            "; ".join(errors))

    def build_command(self, repo_root: pathlib.Path, trial_dir: pathlib.Path,
                      gui: bool) -> ProcessSpec:
        runtime_root, runtime_identity = self._runtime_root(pathlib.Path(repo_root))
        runtime_identity = dict(runtime_identity)
        runtime_identity["fixed_network_ports"] = [
            dict(item) for item in self._FIXED_NETWORK_PORTS]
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


class AdapterRegistry:
    def __init__(self):
        adapters = (
            GroundOnlyAdapter(), PoseOnlyUavAdapter(), AerialBevAdapter(),
            TaskAwareAdapter())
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
