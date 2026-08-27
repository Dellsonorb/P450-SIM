"""Schema for frozen development/evaluation paper scenario definitions."""

from __future__ import annotations

import math
import pathlib
import re
from typing import Any, Mapping

import yaml


FAMILIES = {
    "O0T0": ("O0", "T0"),
    "O1T0": ("O1", "T0"),
    "O0T1": ("O0", "T1"),
    "O1T1": ("O1", "T1"),
    "T2": (None, "T2"),
}
BRICK_DIMENSIONS = [0.240, 0.115, 0.053]
_RESULT_LEAK = re.compile(
    r"\b(?:should|expected).*(?:succeed|fail|pass|select)|"
    r"\b(?:task[-_ ]?aware|rbp|ground[-_ ]?only).*(?:win|better|succeed|fail)",
    re.I,
)


class PaperExperimentError(ValueError):
    pass


def _finite_vector(value, length, label):
    if not isinstance(value, list) or len(value) != length:
        raise PaperExperimentError(f"{label} must contain {length} values")
    if (any(isinstance(item, bool) or not isinstance(item, (int, float))
            for item in value) or
            not all(math.isfinite(float(item)) for item in value)):
        raise PaperExperimentError(f"{label} must be finite numeric values")


def validate_paper_experiment(document: Any, expected_split=None):
    if not isinstance(document, Mapping) or document.get("schema_version") != 1:
        raise PaperExperimentError("schema_version must be 1")
    required = {
        "schema_version", "scenario_id", "split", "family", "random_seed",
        "environment", "perception", "expected_scientific_property",
    }
    if set(document) != required:
        raise PaperExperimentError("paper scenario fields are invalid")
    split = document["split"]
    if split not in ("development", "evaluation") or (
            expected_split is not None and split != expected_split):
        raise PaperExperimentError("scenario split is invalid")
    family = document["family"]
    if family not in FAMILIES:
        raise PaperExperimentError("scenario family is invalid")
    if isinstance(document["random_seed"], bool) or not isinstance(
            document["random_seed"], int):
        raise PaperExperimentError("random_seed must be an integer")

    environment = document["environment"]
    if not isinstance(environment, Mapping) or set(environment) != {
            "brick", "obstacles", "obstacle_density", "environment_type",
            "occlusion_class", "traversability_class"}:
        raise PaperExperimentError("environment fields are invalid")
    expected_o, expected_t = FAMILIES[family]
    if (expected_o is not None and
            environment["occlusion_class"] != expected_o) or \
            environment["traversability_class"] != expected_t:
        raise PaperExperimentError("O/T factors do not match family")
    if expected_o is None and environment["occlusion_class"] not in ("O0", "O1"):
        raise PaperExperimentError("T2 occlusion class must be explicit")
    brick = environment["brick"]
    if not isinstance(brick, Mapping) or set(brick) != {
            "frame", "pose", "orientation_mode", "dimensions"}:
        raise PaperExperimentError("brick fields are invalid")
    if brick["frame"] != "world" or brick["orientation_mode"] != "side_up":
        raise PaperExperimentError("Brick must be side_up in world")
    _finite_vector(brick["pose"], 4, "brick.pose")
    _finite_vector(brick["dimensions"], 3, "brick.dimensions")
    if [float(item) for item in brick["dimensions"]] != BRICK_DIMENSIONS:
        raise PaperExperimentError("Brick dimensions are not frozen")
    obstacles = environment["obstacles"]
    if not isinstance(obstacles, list):
        raise PaperExperimentError("obstacles must be a list")
    roles = []
    for item in obstacles:
        if not isinstance(item, Mapping) or set(item) != {
                "id", "role", "geometry", "pose", "size"}:
            raise PaperExperimentError("obstacle fields are invalid")
        if item["role"] not in ("occlusion", "traversal") or \
                item["geometry"] != "box":
            raise PaperExperimentError("obstacle role/geometry is invalid")
        _finite_vector(item["pose"], 4, "obstacle.pose")
        _finite_vector(item["size"], 3, "obstacle.size")
        roles.append(item["role"])
    if environment["occlusion_class"] == "O1" and "occlusion" not in roles:
        raise PaperExperimentError("O1 requires physical occlusion geometry")
    if environment["occlusion_class"] == "O0" and "occlusion" in roles:
        raise PaperExperimentError("O0 cannot contain occlusion geometry")
    if expected_t in ("T1", "T2") and "traversal" not in roles:
        raise PaperExperimentError("T1/T2 require traversal geometry")
    if expected_t == "T0" and "traversal" in roles:
        raise PaperExperimentError("T0 cannot contain traversal geometry")

    perception = document["perception"]
    if not isinstance(perception, Mapping) or set(perception) != {
            "uav_viewpoint_sequence", "sensor_config"}:
        raise PaperExperimentError("perception fields are invalid")
    if perception["sensor_config"] != "p450_d435_mid360_frozen":
        raise PaperExperimentError("sensor_config is not frozen")
    viewpoints = perception["uav_viewpoint_sequence"]
    if not isinstance(viewpoints, list) or not 1 <= len(viewpoints) <= 5:
        raise PaperExperimentError("viewpoint sequence is invalid")
    for item in viewpoints:
        if not isinstance(item, Mapping) or set(item) != {"id", "world_pose"}:
            raise PaperExperimentError("viewpoint fields are invalid")
        _finite_vector(item["world_pose"], 4, "viewpoint.world_pose")
    statement = document["expected_scientific_property"]
    if not isinstance(statement, str) or not statement.strip() or \
            _RESULT_LEAK.search(statement):
        raise PaperExperimentError("scientific property leaks an algorithm result")
    return document


def load_paper_experiment(path: pathlib.Path, expected_split=None):
    try:
        document = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise PaperExperimentError(str(error)) from error
    return validate_paper_experiment(document, expected_split)
