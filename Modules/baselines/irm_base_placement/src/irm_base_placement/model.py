"""Pure, auditable inverse-reachability representation and ranking."""

from __future__ import annotations

import hashlib
import json
import math
import pathlib
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple


class MapError(ValueError):
    """The offline reachability representation is unsafe to use."""


def _finite(value: Any, name: str) -> float:
    try:
        parsed = float(value)
    except (TypeError, ValueError) as exc:
        raise MapError(f"{name} must be numeric") from exc
    if not math.isfinite(parsed):
        raise MapError(f"{name} must be finite")
    return parsed


def _vector(value: Any, length: int, name: str) -> Tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise MapError(f"{name} must contain {length} values")
    return tuple(_finite(item, name) for item in value)


def normalize_angle(value: float) -> float:
    return math.atan2(math.sin(float(value)), math.cos(float(value)))


def _canonical_float(value: Any) -> float:
    parsed = _finite(value, "URDF value")
    return 0.0 if parsed == 0.0 else parsed


def _attribute_vector(element: ET.Element | None, attribute: str,
                      default: str) -> Tuple[float, ...]:
    text = default if element is None else element.get(attribute, default)
    values = str(text).split()
    expected = len(default.split())
    if len(values) != expected:
        raise MapError("URDF vector has invalid length")
    return tuple(_canonical_float(item) for item in values)


def kinematic_identity(urdf_xml: str, base_frame: str,
                       tip_frame: str) -> Dict[str, Any]:
    """Hash only the real base-to-tool kinematic chain and hard limits.

    Gazebo plugins, meshes and inertial values intentionally do not affect
    this identity.  That lets the same offline map bind to Melodic and the
    audited Noetic/Gazebo 11 wrapper while any kinematic change fails closed.
    """
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError as exc:
        raise MapError(f"robot_description is invalid XML: {exc}") from exc
    joints_by_child = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        parent = joint.find("parent")
        if child is None or parent is None:
            raise MapError("URDF joint is missing parent or child")
        child_name = child.get("link", "")
        if not child_name or child_name in joints_by_child:
            raise MapError("URDF child joint relation is invalid")
        joints_by_child[child_name] = joint

    chain = []
    cursor = str(tip_frame)
    visited = set()
    while cursor != str(base_frame):
        if cursor in visited or cursor not in joints_by_child:
            raise MapError(
                f"no unique kinematic chain from {base_frame} to {tip_frame}")
        visited.add(cursor)
        joint = joints_by_child[cursor]
        joint_type = joint.get("type", "")
        if joint_type not in ("fixed", "revolute", "continuous", "prismatic"):
            raise MapError(f"unsupported URDF joint type: {joint_type}")
        parent = joint.find("parent").get("link")
        origin = joint.find("origin")
        axis = joint.find("axis")
        entry: Dict[str, Any] = {
            "name": joint.get("name", ""),
            "type": joint_type,
            "parent": parent,
            "child": cursor,
            "origin_xyz": _attribute_vector(origin, "xyz", "0 0 0"),
            "origin_rpy": _attribute_vector(origin, "rpy", "0 0 0"),
            "axis": _attribute_vector(axis, "xyz", "1 0 0"),
        }
        if joint_type != "fixed":
            limit = joint.find("limit")
            if limit is None or (joint_type != "continuous" and
                                 (limit.get("lower") is None or
                                  limit.get("upper") is None)):
                raise MapError(f"joint {entry['name']} is missing hard limits")
            if joint_type == "continuous":
                entry["limit"] = {"lower": -math.pi, "upper": math.pi}
            else:
                lower = _canonical_float(limit.get("lower"))
                upper = _canonical_float(limit.get("upper"))
                if upper <= lower:
                    raise MapError(f"joint {entry['name']} has invalid limits")
                entry["limit"] = {"lower": lower, "upper": upper}
        chain.append(entry)
        cursor = parent
    chain.reverse()
    if not chain:
        raise MapError("kinematic chain must not be empty")
    document = {
        "base_frame": str(base_frame),
        "tip_frame": str(tip_frame),
        "chain": chain,
    }
    encoded = json.dumps(
        document, sort_keys=True, separators=(",", ":"),
        allow_nan=False).encode("utf-8")
    limits = {
        item["name"]: dict(item["limit"])
        for item in chain if "limit" in item
    }
    return {
        "base_frame": str(base_frame),
        "tip_frame": str(tip_frame),
        "chain": chain,
        "joint_limits": limits,
        "sha256": hashlib.sha256(encoded).hexdigest(),
    }


@dataclass(frozen=True)
class ReachabilitySample:
    identifier: str
    target_x: float
    target_y: float
    relative_tool_yaw: float
    successful_seeds: int
    tested_seeds: int
    reachability: float
    joint_margin: float


@dataclass(frozen=True)
class ReachabilityMap:
    model: str
    base_frame: str
    tip_frame: str
    kinematic_sha256: str
    orientation_mode: str
    samples: Tuple[ReachabilitySample, ...]
    document_sha256: str
    document: Mapping[str, Any]


@dataclass(frozen=True)
class Candidate:
    identifier: str
    x: float
    y: float
    yaw: float
    target_x: float
    target_y: float
    relative_tool_yaw: float
    reachability: float
    joint_margin: float


def load_reachability_map(path: pathlib.Path,
                          current_identity: Mapping[str, Any]) -> ReachabilityMap:
    try:
        raw = pathlib.Path(path).read_bytes()
        document = json.loads(raw.decode("utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise MapError(f"cannot read reachability map: {exc}") from exc
    if not isinstance(document, Mapping) or document.get("schema_version") != 1:
        raise MapError("reachability map schema_version must be 1")
    robot = document.get("robot")
    generation = document.get("generation")
    contract = document.get("target_contract")
    samples = document.get("samples")
    if not all(isinstance(item, Mapping)
               for item in (robot, generation, contract)):
        raise MapError("reachability map metadata is incomplete")
    if generation.get("method") != \
            "moveit_compute_ik_then_state_validity" or \
            generation.get("collision_checking") is not True:
        raise MapError(
            "reachability map was not collision-checked by MoveIt validity")
    base = str(robot.get("base_frame", ""))
    tip = str(robot.get("tip_frame", ""))
    expected_hash = str(current_identity.get("sha256", ""))
    if (base != current_identity.get("base_frame") or
            tip != current_identity.get("tip_frame") or
            robot.get("kinematic_sha256") != expected_hash):
        raise MapError("reachability map kinematic identity mismatch")
    if robot.get("joint_limits") != current_identity.get("joint_limits"):
        raise MapError("reachability map joint limits mismatch")
    if contract.get("orientation_mode") != "side_up" or \
            tuple(contract.get("dimensions") or ()) != (0.240, 0.115, 0.053):
        raise MapError("reachability map target contract is not side_up")
    _finite(contract.get("pregrasp_z"), "pregrasp_z")
    _finite(contract.get("grasp_z"), "grasp_z")
    _vector(contract.get("tool_rpy"), 3, "tool_rpy")
    if not isinstance(samples, list) or not samples:
        raise MapError("reachability map contains no samples")
    parsed = []
    identifiers = set()
    for index, item in enumerate(samples):
        if not isinstance(item, Mapping):
            raise MapError(f"sample {index} is invalid")
        identifier = str(item.get("id", ""))
        if not identifier or identifier in identifiers:
            raise MapError("reachability sample identifiers must be unique")
        identifiers.add(identifier)
        successful = item.get("successful_seeds")
        tested = item.get("tested_seeds")
        if (isinstance(successful, bool) or isinstance(tested, bool) or
                not isinstance(successful, int) or not isinstance(tested, int) or
                successful <= 0 or tested <= 0 or successful > tested):
            raise MapError("reachability sample seed counts are invalid")
        reachability = _finite(item.get("reachability"), "reachability")
        margin = _finite(item.get("joint_margin"), "joint_margin")
        if (not 0.0 < reachability <= 1.0 or not 0.0 <= margin <= 1.0 or
                abs(reachability - successful / float(tested)) > 1e-9):
            raise MapError("reachability sample score is inconsistent")
        parsed.append(ReachabilitySample(
            identifier, _finite(item.get("target_x"), "target_x"),
            _finite(item.get("target_y"), "target_y"),
            normalize_angle(_finite(item.get("relative_tool_yaw"),
                                    "relative_tool_yaw")),
            successful, tested, reachability, margin))
    return ReachabilityMap(
        model=str(robot.get("model", "")), base_frame=base, tip_frame=tip,
        kinematic_sha256=expected_hash,
        orientation_mode="side_up", samples=tuple(parsed),
        document_sha256=hashlib.sha256(raw).hexdigest(), document=document)


def generate_candidates(brick_pose: Sequence[float], reachability: ReachabilityMap,
                        arm_mount: Sequence[float],
                        minimum_reachability: float) -> Tuple[Candidate, ...]:
    brick = _vector(brick_pose, 3, "brick_pose")
    mount = _vector(arm_mount, 2, "arm_mount")
    threshold = _finite(minimum_reachability, "minimum_reachability")
    if not 0.0 < threshold <= 1.0:
        raise MapError("minimum_reachability must be in (0, 1]")
    result = []
    for sample in reachability.samples:
        if sample.reachability < threshold:
            continue
        base_yaw = normalize_angle(brick[2] - sample.relative_tool_yaw)
        cosine = math.cos(base_yaw)
        sine = math.sin(base_yaw)
        local_x = mount[0] + sample.target_x
        local_y = mount[1] + sample.target_y
        result.append(Candidate(
            sample.identifier,
            brick[0] - cosine * local_x + sine * local_y,
            brick[1] - sine * local_x - cosine * local_y,
            base_yaw, sample.target_x, sample.target_y,
            sample.relative_tool_yaw, sample.reachability,
            sample.joint_margin))
    if not result:
        raise MapError("reachability map has no sample above threshold")
    return tuple(result)


def rank_feasible(values: Iterable[Tuple[Candidate, float, float]]):
    """Classical IRM order: reachability, joint margin, then travel/turn."""
    return sorted(
        values,
        key=lambda item: (-item[0].reachability, -item[0].joint_margin,
                          _finite(item[1], "path_length"),
                          abs(_finite(item[2], "initial_turn")),
                          item[0].identifier))
