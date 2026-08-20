"""Pure geometry and camera checks for the shared-world M2 smoke."""

from dataclasses import dataclass
import math

import yaml


class PreflightError(ValueError):
    pass


@dataclass(frozen=True)
class Scenario:
    scenario_id: str
    model_names: dict
    bunker_pose: tuple
    brick_pose: tuple
    p450_initial: tuple
    viewpoint_id: str
    viewpoint: tuple
    viewpoint_command: tuple
    geometry: dict
    camera: dict


def _finite_tuple(value, length, name):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise PreflightError("{} must contain {} values".format(name, length))
    result = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in result):
        raise PreflightError("{} must be finite".format(name))
    return result


def load_scenario(path):
    try:
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise PreflightError(str(error))
    expected = {
        "scenario_id", "models", "bunker_pose", "brick_pose", "p450_initial",
        "viewpoint", "geometry", "camera",
    }
    if not isinstance(document, dict) or set(document) != expected:
        raise PreflightError("scenario keys are invalid")
    if set(document["models"]) != {"bunker", "brick", "p450"}:
        raise PreflightError("model names are invalid")
    if not all(isinstance(value, str) and value for value in document["models"].values()):
        raise PreflightError("model names must be non-empty strings")
    viewpoint = document["viewpoint"]
    if not isinstance(viewpoint, dict) or set(viewpoint) != {
            "id", "world_pose", "command_pose"}:
        raise PreflightError("viewpoint is invalid")
    if not isinstance(viewpoint["id"], str) or not viewpoint["id"]:
        raise PreflightError("viewpoint id is invalid")
    geometry = {key: float(value) for key, value in document["geometry"].items()}
    if not all(math.isfinite(value) and value > 0.0 for value in geometry.values()):
        raise PreflightError("geometry values must be positive finite numbers")
    camera = dict(document["camera"])
    for key in ("pixel_margin", "min_depth", "max_depth"):
        camera[key] = float(camera[key])
    return Scenario(
        document["scenario_id"], dict(document["models"]),
        _finite_tuple(document["bunker_pose"], 4, "bunker_pose"),
        _finite_tuple(document["brick_pose"], 4, "brick_pose"),
        _finite_tuple(document["p450_initial"], 4, "p450_initial"),
        viewpoint["id"],
        _finite_tuple(viewpoint["world_pose"], 4, "viewpoint.world_pose"),
        _finite_tuple(viewpoint["command_pose"], 4, "viewpoint.command_pose"),
        geometry, camera,
    )


def point_to_segment_distance_xy(point, start, end):
    px, py = (float(point[0]), float(point[1]))
    sx, sy = (float(start[0]), float(start[1]))
    ex, ey = (float(end[0]), float(end[1]))
    dx, dy = ex - sx, ey - sy
    length_squared = dx * dx + dy * dy
    if length_squared <= 1e-12:
        return math.hypot(px - sx, py - sy)
    fraction = max(0.0, min(1.0, ((px - sx) * dx + (py - sy) * dy) /
                            length_squared))
    return math.hypot(px - (sx + fraction * dx), py - (sy + fraction * dy))


def _xy_distance(first, second):
    return math.hypot(float(first[0]) - float(second[0]),
                      float(first[1]) - float(second[1]))


def _assert_expected(actual, expected, xy_tolerance, z_tolerance, name):
    if _xy_distance(actual, expected) > xy_tolerance or \
            abs(float(actual[2]) - float(expected[2])) > z_tolerance:
        raise PreflightError("{}_INITIAL_POSE".format(name.upper()))


def check_initial_geometry(scenario, bunker_pose, brick_pose, p450_pose):
    geometry = scenario.geometry
    _assert_expected(bunker_pose, scenario.bunker_pose,
                     geometry["initial_xy_tolerance"],
                     geometry["initial_z_tolerance"], "bunker")
    _assert_expected(brick_pose, scenario.brick_pose,
                     geometry["initial_xy_tolerance"],
                     geometry["initial_z_tolerance"], "brick")
    _assert_expected(p450_pose, scenario.p450_initial,
                     geometry["initial_xy_tolerance"],
                     geometry["initial_z_tolerance"], "p450")
    bunker_brick = _xy_distance(bunker_pose, brick_pose)
    if bunker_brick <= (geometry["bunker_radius"] + geometry["brick_radius"] +
                        geometry["model_clearance"]):
        raise PreflightError("BUNKER_BRICK_CLEARANCE")
    approach_min = geometry["approach_distance_min"]
    approach_max = geometry["approach_distance_max"]
    if not approach_min <= bunker_brick <= approach_max:
        raise PreflightError("APPROACH_DISTANCE")
    p450_bunker = _xy_distance(p450_pose, bunker_pose)
    if p450_bunker <= (geometry["p450_radius"] + geometry["bunker_radius"] +
                       geometry["model_clearance"]):
        raise PreflightError("P450_BUNKER_CLEARANCE")
    p450_brick = _xy_distance(p450_pose, brick_pose)
    if p450_brick <= (geometry["p450_radius"] + geometry["brick_radius"] +
                      geometry["model_clearance"]):
        raise PreflightError("P450_BRICK_CLEARANCE")
    path_bunker = point_to_segment_distance_xy(
        bunker_pose, p450_pose, scenario.viewpoint)
    if path_bunker <= geometry["p450_path_bunker_clearance"]:
        raise PreflightError("P450_PATH_CLEARANCE_BUNKER")
    path_brick = point_to_segment_distance_xy(
        brick_pose, p450_pose, scenario.viewpoint)
    if path_brick <= geometry["p450_path_brick_clearance"]:
        raise PreflightError("P450_PATH_CLEARANCE_BRICK")
    return {
        "bunker_brick_xy": bunker_brick,
        "p450_bunker_xy": p450_bunker,
        "p450_brick_xy": p450_brick,
        "p450_path_bunker_xy": path_bunker,
        "p450_path_brick_xy": path_brick,
    }


def check_optical_visibility(point_optical, camera_k, width, height, margin,
                             min_depth, max_depth):
    point = _finite_tuple(point_optical, 3, "point_optical")
    matrix = _finite_tuple(camera_k, 9, "camera_k")
    x, y, depth = point
    if depth <= 0.0:
        raise PreflightError("NONPOSITIVE_DEPTH")
    if not float(min_depth) <= depth <= float(max_depth):
        raise PreflightError("DEPTH_OUT_OF_RANGE")
    fx, fy = matrix[0], matrix[4]
    cx, cy = matrix[2], matrix[5]
    if fx <= 0.0 or fy <= 0.0:
        raise PreflightError("INVALID_CAMERA_INTRINSICS")
    u = fx * x / depth + cx
    v = fy * y / depth + cy
    margin = float(margin)
    if not (margin <= u < float(width) - margin and
            margin <= v < float(height) - margin):
        raise PreflightError(
            "OUTSIDE_IMAGE_MARGIN:u={:.3f},v={:.3f},depth={:.3f}".format(
                u, v, depth))
    return {"u": u, "v": v, "depth": depth}
