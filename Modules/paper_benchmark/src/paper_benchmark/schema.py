"""Strict input schemas and canonical hashes for benchmark trials."""

from __future__ import annotations

import copy
import hashlib
import json
import math
import pathlib
import re
from dataclasses import dataclass
from typing import Any, Dict, Iterable, Mapping, Sequence

import yaml


ADAPTERS = {
    "ground_only": "ground_only",
    "pose_only_uav": "pose_only_uav",
    "aerial_bev": "aerial_bev_single_candidate",
    "rbp": "reachability_based_base_placement",
    "task_aware": "task_aware",
}
BRICK_DIMENSIONS = (0.240, 0.115, 0.053)
_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


class SchemaError(ValueError):
    """Raised when benchmark input violates the frozen v1 contract."""


@dataclass(frozen=True)
class ValidatedDocument:
    data: Dict[str, Any]
    sha256: str


def canonical_bytes(value: Mapping[str, Any]) -> bytes:
    return json.dumps(
        value, sort_keys=True, separators=(",", ":"),
        ensure_ascii=False, allow_nan=False).encode("utf-8")


def canonical_hash(value: Mapping[str, Any]) -> str:
    return hashlib.sha256(canonical_bytes(value)).hexdigest()


def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise SchemaError(f"{path} must be a mapping")
    return value


def _keys(value: Mapping[str, Any], required: Iterable[str], path: str) -> None:
    required = set(required)
    actual = set(value)
    missing = sorted(required - actual)
    unexpected = sorted(actual - required)
    if missing:
        raise SchemaError(f"{path} missing fields: {', '.join(missing)}")
    if unexpected:
        raise SchemaError(f"{path} unexpected fields: {', '.join(unexpected)}")


def _identifier(value: Any, path: str) -> str:
    if not isinstance(value, str) or not _ID.fullmatch(value):
        raise SchemaError(f"{path} must be a non-empty identifier")
    return value


def _text(value: Any, path: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise SchemaError(f"{path} must be a non-empty string")
    return value


def _finite(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SchemaError(f"{path} must be numeric")
    parsed = float(value)
    if not math.isfinite(parsed):
        raise SchemaError(f"{path} must be finite")
    return parsed


def _vector(value: Any, length: int, path: str,
            positive: bool = False) -> Sequence[float]:
    if not isinstance(value, list) or len(value) != length:
        raise SchemaError(f"{path} must contain exactly {length} values")
    parsed = [_finite(item, f"{path}[{index}]")
              for index, item in enumerate(value)]
    if positive and any(item <= 0.0 for item in parsed):
        raise SchemaError(f"{path} values must be positive")
    return parsed


def _validate_obstacle(value: Any, index: int) -> None:
    path = f"scenario.environment.obstacles[{index}]"
    value = _mapping(value, path)
    _keys(value, ("id", "role", "geometry", "pose", "size"), path)
    _identifier(value["id"], f"{path}.id")
    _text(value["role"], f"{path}.role")
    if value["geometry"] != "box":
        raise SchemaError(f"{path}.geometry must be box")
    _vector(value["pose"], 4, f"{path}.pose")
    _vector(value["size"], 3, f"{path}.size", positive=True)


def validate_scenario(payload: Any) -> ValidatedDocument:
    data = _mapping(payload, "scenario")
    _keys(data, ("schema_version", "id", "environment", "perception", "task"),
          "scenario")
    if data["schema_version"] != 1 or isinstance(data["schema_version"], bool):
        raise SchemaError("scenario.schema_version must be 1")
    _identifier(data["id"], "scenario.id")

    environment = _mapping(data["environment"], "scenario.environment")
    _keys(environment, ("type", "obstacle_density", "task_region", "brick",
                        "obstacles"), "scenario.environment")
    _text(environment["type"], "scenario.environment.type")
    if environment["obstacle_density"] not in ("none", "low", "medium", "high"):
        raise SchemaError("scenario.environment.obstacle_density is invalid")
    task_region = _mapping(environment["task_region"],
                           "scenario.environment.task_region")
    _keys(task_region, ("center", "size"), "scenario.environment.task_region")
    _vector(task_region["center"], 2, "scenario.environment.task_region.center")
    _vector(task_region["size"], 2, "scenario.environment.task_region.size",
            positive=True)

    brick = _mapping(environment["brick"], "scenario.environment.brick")
    _keys(brick, ("frame", "pose", "orientation_mode", "dimensions"),
          "scenario.environment.brick")
    if brick["frame"] != "world":
        raise SchemaError("scenario.environment.brick.frame must be world")
    _vector(brick["pose"], 4, "scenario.environment.brick.pose")
    if brick["orientation_mode"] != "side_up":
        raise SchemaError("scenario.environment.brick.orientation_mode must be side_up")
    dimensions = _vector(brick["dimensions"], 3,
                         "scenario.environment.brick.dimensions", positive=True)
    if any(not math.isclose(actual, expected, abs_tol=1e-9, rel_tol=0.0)
           for actual, expected in zip(dimensions, BRICK_DIMENSIONS)):
        raise SchemaError("scenario.environment.brick.dimensions must be [0.240, 0.115, 0.053]")
    obstacles = environment["obstacles"]
    if not isinstance(obstacles, list):
        raise SchemaError("scenario.environment.obstacles must be a list")
    for index, obstacle in enumerate(obstacles):
        _validate_obstacle(obstacle, index)
    obstacle_ids = [obstacle["id"] for obstacle in obstacles]
    if len(obstacle_ids) != len(set(obstacle_ids)):
        raise SchemaError("scenario.environment.obstacle ids must be unique")

    perception = _mapping(data["perception"], "scenario.perception")
    _keys(perception, ("sensor_profile", "viewpoint_count", "viewpoints"),
          "scenario.perception")
    if perception["sensor_profile"] != "p450_d435_mid360":
        raise SchemaError("scenario.perception.sensor_profile is unsupported")
    count = perception["viewpoint_count"]
    if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= 5:
        raise SchemaError("scenario.perception.viewpoint_count must be in [1, 5]")
    viewpoints = perception["viewpoints"]
    if not isinstance(viewpoints, list) or len(viewpoints) != count:
        raise SchemaError("scenario.perception.viewpoint_count must match viewpoints")
    viewpoint_ids = []
    for index, viewpoint in enumerate(viewpoints):
        path = f"scenario.perception.viewpoints[{index}]"
        viewpoint = _mapping(viewpoint, path)
        _keys(viewpoint, ("id", "world_pose", "command_pose"), path)
        viewpoint_ids.append(_identifier(viewpoint["id"], f"{path}.id"))
        _vector(viewpoint["world_pose"], 4, f"{path}.world_pose")
        _vector(viewpoint["command_pose"], 4, f"{path}.command_pose")
    if len(viewpoint_ids) != len(set(viewpoint_ids)):
        raise SchemaError("scenario.perception viewpoint ids must be unique")

    task = _mapping(data["task"], "scenario.task")
    _keys(task, ("method",), "scenario.task")
    if task["method"] not in ADAPTERS:
        raise SchemaError("scenario.task.method is unsupported")
    copied = copy.deepcopy(dict(data))
    return ValidatedDocument(copied, canonical_hash(copied))


def validate_baselines(payload: Any) -> ValidatedDocument:
    data = _mapping(payload, "baseline")
    _keys(data, ("schema_version", "methods"), "baseline")
    if data["schema_version"] != 1 or isinstance(data["schema_version"], bool):
        raise SchemaError("baseline.schema_version must be 1")
    methods = _mapping(data["methods"], "baseline.methods")
    if set(methods) != set(ADAPTERS):
        raise SchemaError("baseline.methods must define exactly the five controlled methods")
    for method, expected_adapter in ADAPTERS.items():
        entry = _mapping(methods[method], f"baseline.methods.{method}")
        _keys(entry, ("adapter",), f"baseline.methods.{method}")
        if entry["adapter"] != expected_adapter:
            raise SchemaError(
                f"baseline.methods.{method}.adapter must be {expected_adapter}")
    copied = copy.deepcopy(dict(data))
    return ValidatedDocument(copied, canonical_hash(copied))


def _load(path: pathlib.Path) -> Any:
    try:
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise SchemaError(f"cannot load {path}: {exc}") from exc


def load_scenario(path: pathlib.Path) -> ValidatedDocument:
    return validate_scenario(_load(pathlib.Path(path)))


def load_baselines(path: pathlib.Path) -> ValidatedDocument:
    return validate_baselines(_load(pathlib.Path(path)))
