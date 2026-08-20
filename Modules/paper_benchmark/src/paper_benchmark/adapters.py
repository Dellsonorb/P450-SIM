"""Controlled adapters for the four frozen benchmark methods."""

from __future__ import annotations

import math
import pathlib
from dataclasses import dataclass, field
from typing import Any, Dict, Mapping, Tuple


class AdapterError(RuntimeError):
    """Raised before launch when an adapter contract cannot be satisfied."""


@dataclass(frozen=True)
class ProcessSpec:
    name: str
    command: Tuple[str, ...]
    environment: Mapping[str, str] = field(default_factory=dict)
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

    def build_command(self, repo_root: pathlib.Path, trial_dir: pathlib.Path,
                      gui: bool) -> ProcessSpec:
        runner = (pathlib.Path(repo_root) / "Modules" / "system_baseline_freeze" /
                  "scripts" / "run_baseline_smoke.bash")
        if not runner.is_file() or not runner.stat().st_mode & 0o111:
            raise AdapterError(f"frozen runner is unavailable or not executable: {runner}")
        return ProcessSpec(
            name="task_aware_frozen_baseline",
            command=(
                str(runner), "--scenario-id", "clear_nominal_side_up",
                "--run-dir", str(pathlib.Path(trial_dir) / "raw"),
                f"--gui={'true' if gui else 'false'}"),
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
