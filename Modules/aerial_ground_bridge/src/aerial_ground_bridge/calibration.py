"""Strict loader for auditable planar world/map/odom calibration."""

from dataclasses import dataclass
import math

import yaml

from aerial_ground_bridge.bridge_core import BridgeRejected, validate_planar_transform


class CalibrationError(ValueError):
    pass


@dataclass(frozen=True)
class CalibrationTransform:
    parent: str
    child: str
    translation: tuple
    rotation: tuple


@dataclass(frozen=True)
class Calibration:
    calibration_id: str
    calibration_source: str
    valid_for: str
    transforms: tuple


def _exact_keys(mapping, expected, name):
    if not isinstance(mapping, dict) or set(mapping) != set(expected):
        raise CalibrationError("{} keys must be exactly {}".format(name, sorted(expected)))


def _nonempty_string(document, field):
    value = document[field]
    if not isinstance(value, str) or not value.strip():
        raise CalibrationError("{} must be a non-empty string".format(field))
    return value.strip()


def _numeric_map(mapping, keys, name):
    _exact_keys(mapping, keys, name)
    try:
        values = tuple(float(mapping[key]) for key in keys)
    except (TypeError, ValueError) as error:
        raise CalibrationError("{} values must be numeric: {}".format(name, error))
    if not all(math.isfinite(value) for value in values):
        raise CalibrationError("{} values must be finite".format(name))
    return values


def load_calibration(path):
    if not isinstance(path, str) or not path:
        raise CalibrationError("an explicit calibration path is required")
    try:
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise CalibrationError(str(error))
    _exact_keys(
        document,
        ("calibration_id", "calibration_source", "valid_for", "transforms"),
        "calibration",
    )
    calibration_id = _nonempty_string(document, "calibration_id")
    calibration_source = _nonempty_string(document, "calibration_source")
    valid_for = _nonempty_string(document, "valid_for")
    raw_transforms = document["transforms"]
    if not isinstance(raw_transforms, list) or len(raw_transforms) != 2:
        raise CalibrationError("transforms must contain exactly world->map and map->odom")
    expected_chain = (("world", "map"), ("map", "odom"))
    transforms = []
    for index, raw in enumerate(raw_transforms):
        _exact_keys(raw, ("parent", "child", "translation", "rotation"),
                    "transform[{}]".format(index))
        parent = raw["parent"]
        child = raw["child"]
        if (parent, child) != expected_chain[index]:
            raise CalibrationError("transform chain must be world->map->odom")
        translation = _numeric_map(raw["translation"], ("x", "y", "z"),
                                   "translation[{}]".format(index))
        rotation = _numeric_map(raw["rotation"], ("x", "y", "z", "w"),
                                "rotation[{}]".format(index))
        try:
            validate_planar_transform(translation, rotation, 0.02)
        except BridgeRejected as error:
            raise CalibrationError("{}: {}".format(error.reason, error.detail))
        norm = math.sqrt(sum(value * value for value in rotation))
        normalized_rotation = tuple(value / norm for value in rotation)
        transforms.append(CalibrationTransform(
            parent, child, translation, normalized_rotation
        ))
    return Calibration(
        calibration_id, calibration_source, valid_for, tuple(transforms)
    )
