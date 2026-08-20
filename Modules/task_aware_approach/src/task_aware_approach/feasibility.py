"""Fail-closed task feasibility gates and deterministic candidate ranking."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from .model import ApproachCandidate, normalize_angle


class InvalidEvidence(ValueError):
    """Candidate evidence cannot be safely interpreted."""


def _finite(value, name):
    converted = float(value)
    if not math.isfinite(converted):
        raise InvalidEvidence("{} must be finite".format(name))
    return converted


def _non_negative(value, name):
    converted = _finite(value, name)
    if converted < 0.0:
        raise InvalidEvidence("{} must be non-negative".format(name))
    return converted


def _unit_cost(value, name):
    converted = _finite(value, name)
    if not 0.0 <= converted <= 1.0:
        raise InvalidEvidence("{} must be in [0, 1]".format(name))
    return converted


def _clamp_unit(value):
    return max(0.0, min(1.0, float(value)))


def _planar_yaw(quaternion, tolerance, name):
    if len(quaternion) != 4:
        raise InvalidEvidence(name + " quaternion requires four values")
    x, y, z, w = tuple(_finite(value, name + " quaternion")
                       for value in quaternion)
    tolerance = _non_negative(tolerance, name + " planarity_tolerance")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-9 or abs(norm - 1.0) > 1e-3:
        raise InvalidEvidence(name + " quaternion is not unit length")
    x, y, z, w = (value / norm for value in (x, y, z, w))
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    pitch_value = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_value)
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    if abs(roll) > tolerance or abs(pitch) > tolerance:
        raise InvalidEvidence(name + " transform is not planar")
    return normalize_angle(yaw)


def validate_snapshot_time(stamp, now, max_age, future_tolerance, name):
    stamp = _finite(stamp, name + " stamp")
    now = _finite(now, name + " now")
    max_age = _non_negative(max_age, name + " max_age")
    future_tolerance = _non_negative(
        future_tolerance, name + " future_tolerance")
    if stamp <= 0.0:
        raise InvalidEvidence(name + " stamp is zero")
    age = now - stamp
    if age > max_age:
        raise InvalidEvidence(name + " snapshot is stale")
    if age < -future_tolerance:
        raise InvalidEvidence(name + " snapshot is from the future")


def validate_costmap_metadata(frame_id, target_frame, stamp, now, origin_z,
                              origin_quaternion, max_age, future_tolerance,
                              planarity_tolerance):
    if str(frame_id).lstrip("/") != str(target_frame).lstrip("/"):
        raise InvalidEvidence("costmap frame is untrusted")
    validate_snapshot_time(
        stamp, now, max_age, future_tolerance, "costmap")
    if abs(_finite(origin_z, "costmap origin_z")) > planarity_tolerance:
        raise InvalidEvidence("costmap origin is not planar")
    yaw = _planar_yaw(
        origin_quaternion, planarity_tolerance, "costmap origin")
    if abs(yaw) > planarity_tolerance:
        raise InvalidEvidence("rotated costmap origin is unsupported")


def validate_planar_transform(translation, quaternion, stamp, now, max_age,
                              future_tolerance, planarity_tolerance):
    if len(translation) != 3:
        raise InvalidEvidence("planning translation requires three values")
    tuple(_finite(value, "planning translation") for value in translation)
    validate_snapshot_time(
        stamp, now, max_age, future_tolerance, "planning transform")
    return _planar_yaw(
        quaternion, planarity_tolerance, "planning transform")


def validate_planar_quaternion(quaternion, planarity_tolerance,
                               name="plan pose"):
    return _planar_yaw(quaternion, planarity_tolerance, name)


def validate_optional_path_frame(path_frame, target_frame):
    """Validate a Path envelope without trusting it over pose headers.

    ROS1 move_base's GetPlan service leaves ``Path.header.frame_id`` empty,
    while each returned PoseStamped carries the planner frame.  Accept that
    standard envelope omission; a present envelope must still match, and the
    caller must validate every pose frame independently.
    """
    normalized_target = str(target_frame).lstrip("/")
    if not normalized_target:
        raise InvalidEvidence("PLAN_TARGET_FRAME_MISSING")
    normalized_path = str(path_frame).lstrip("/")
    if normalized_path and normalized_path != normalized_target:
        raise InvalidEvidence("PLAN_FRAME_MISMATCH")
    return normalized_target


def validate_plan_geometry(path, start, goal, start_position_tolerance,
                           goal_position_tolerance, goal_yaw_tolerance):
    start = tuple(_finite(value, "plan start") for value in start)
    goal = tuple(_finite(value, "plan goal") for value in goal)
    if len(start) != 3 or len(goal) != 3:
        raise InvalidEvidence("plan endpoints require three values")
    poses = tuple(tuple(_finite(value, "plan pose") for value in pose)
                  for pose in path)
    if not poses or any(len(pose) != 3 for pose in poses):
        raise InvalidEvidence("plan path is empty or malformed")
    start_tolerance = _non_negative(
        start_position_tolerance, "plan start tolerance")
    goal_tolerance = _non_negative(
        goal_position_tolerance, "plan goal tolerance")
    yaw_tolerance = _non_negative(goal_yaw_tolerance, "plan yaw tolerance")
    if math.hypot(poses[0][0] - start[0], poses[0][1] - start[1]) > \
            start_tolerance:
        raise InvalidEvidence("PLAN_START_MISMATCH")
    if math.hypot(poses[-1][0] - goal[0], poses[-1][1] - goal[1]) > \
            goal_tolerance:
        raise InvalidEvidence("PLAN_GOAL_POSITION_MISMATCH")
    if abs(normalize_angle(poses[-1][2] - goal[2])) > yaw_tolerance:
        raise InvalidEvidence("PLAN_GOAL_YAW_MISMATCH")
    return (start,) + poses + (goal,)


def interpolate_plan_path(path, linear_step, angular_step):
    """Densify every path segment, including exact appended endpoints."""
    poses = tuple(tuple(_finite(value, "plan pose") for value in pose)
                  for pose in path)
    if not poses or any(len(pose) != 3 for pose in poses):
        raise InvalidEvidence("plan path is empty or malformed")
    linear_step = _finite(linear_step, "path linear_step")
    angular_step = _finite(angular_step, "path angular_step")
    if linear_step <= 0.0 or angular_step <= 0.0:
        raise InvalidEvidence("path interpolation steps must be positive")
    result = [poses[0]]
    for start, end in zip(poses[:-1], poses[1:]):
        distance = math.hypot(end[0] - start[0], end[1] - start[1])
        rotation = normalize_angle(end[2] - start[2])
        count = max(1, int(math.ceil(max(
            distance / linear_step, abs(rotation) / angular_step))))
        for index in range(1, count + 1):
            ratio = index / float(count)
            result.append((
                start[0] + (end[0] - start[0]) * ratio,
                start[1] + (end[1] - start[1]) * ratio,
                normalize_angle(start[2] + rotation * ratio),
            ))
    return tuple(result)


@dataclass(frozen=True)
class ManipulationMetrics:
    reachable: bool
    reach: float
    lateral: float
    relative_yaw: float
    reach_margin: float
    lateral_margin: float
    conditioning_cost: float


@dataclass(frozen=True)
class ObservabilityMetrics:
    observable: bool
    forward: float
    lateral: float
    forward_margin: float
    lateral_margin: float
    minimum_margin: float
    observability_cost: float


@dataclass(frozen=True)
class CandidateEvidence:
    candidate: ApproachCandidate
    footprint_clear: Optional[bool]
    footprint_reason: str
    plan_available: Optional[bool]
    path_length: Optional[float]
    initial_turn: Optional[float]
    target_sweep_clear: Optional[bool]
    target_sweep_reason: str
    manipulation: Optional[ManipulationMetrics]
    observability: Optional[ObservabilityMetrics]
    navigation_supported: Optional[bool] = True
    navigation_reason: str = "SUPPORTED"
    plan_reason: str = "NOT_CHECKED"
    validated_path: Optional[Tuple[Tuple[float, float, float], ...]] = None
    aerial: Optional[object] = None


@dataclass(frozen=True)
class ScoringWeights:
    path: float
    initial_turn: float
    manipulation: float
    observability: float

    def __post_init__(self):
        values = tuple(_finite(value, "score weight") for value in (
            self.path, self.initial_turn, self.manipulation,
            self.observability,
        ))
        if any(value < 0.0 for value in values):
            raise InvalidEvidence("score weights must be non-negative")
        if abs(sum(values) - 1.0) > 1e-9:
            raise InvalidEvidence("score weights must sum to one")


@dataclass(frozen=True)
class EvaluatedCandidate:
    candidate: ApproachCandidate
    feasible: bool
    score: Optional[float]
    rejection_reasons: Tuple[str, ...]
    score_components: dict
    evidence: CandidateEvidence
    base_score: Optional[float] = None
    aerial_adjustment: Optional[float] = None
    final_score: Optional[float] = None


@dataclass(frozen=True)
class SelectionResult:
    state: str
    reason: str
    selected: Optional[EvaluatedCandidate]
    evaluated: Tuple[EvaluatedCandidate, ...]


def _relative_brick(candidate, brick_pose):
    if len(brick_pose) != 3:
        raise InvalidEvidence("brick_pose requires three values")
    brick = tuple(_finite(value, "brick_pose") for value in brick_pose)
    dx = brick[0] - _finite(candidate.x, "candidate.x")
    dy = brick[1] - _finite(candidate.y, "candidate.y")
    yaw = _finite(candidate.yaw, "candidate.yaw")
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    forward = cosine * dx + sine * dy
    lateral = -sine * dx + cosine * dy
    relative_yaw = normalize_angle(brick[2] - yaw)
    if relative_yaw > math.pi / 2.0:
        relative_yaw -= math.pi
    elif relative_yaw < -math.pi / 2.0:
        relative_yaw += math.pi
    return forward, lateral, relative_yaw


def manipulation_metrics(candidate, brick_pose, arm_offset, reach_min,
                         reach_max, lateral_limit, position_uncertainty):
    if len(arm_offset) != 2:
        raise InvalidEvidence("arm_offset requires two values")
    arm_x, arm_y = tuple(_finite(value, "arm_offset") for value in arm_offset)
    reach_min = _non_negative(reach_min, "reach_min")
    reach_max = _non_negative(reach_max, "reach_max")
    lateral_limit = _non_negative(lateral_limit, "lateral_limit")
    uncertainty = _non_negative(position_uncertainty, "position_uncertainty")
    if reach_min <= 0.0 or reach_max <= reach_min or lateral_limit <= 0.0:
        raise InvalidEvidence("manipulation envelope is invalid")

    base_forward, base_lateral, relative_yaw = _relative_brick(
        candidate, brick_pose)
    forward = base_forward - arm_x
    lateral = base_lateral - arm_y
    reach = math.hypot(forward, lateral)
    near_margin = reach - uncertainty - reach_min
    far_margin = reach_max - reach - uncertainty
    reach_margin = min(near_margin, far_margin)
    lateral_margin = lateral_limit - abs(lateral) - uncertainty
    reachable = reach_margin >= 0.0 and lateral_margin >= 0.0

    reach_center = (reach_min + reach_max) * 0.5
    reach_half_span = (reach_max - reach_min) * 0.5
    reach_cost = _clamp_unit(abs(reach - reach_center) / reach_half_span)
    lateral_cost = _clamp_unit(abs(lateral) / lateral_limit)
    yaw_cost = _clamp_unit(abs(relative_yaw) / (math.pi / 2.0))
    conditioning_cost = (
        0.40 * reach_cost + 0.25 * lateral_cost + 0.35 * yaw_cost)
    return ManipulationMetrics(
        reachable=reachable,
        reach=reach,
        lateral=lateral,
        relative_yaw=relative_yaw,
        reach_margin=reach_margin,
        lateral_margin=lateral_margin,
        conditioning_cost=conditioning_cost,
    )


def observability_metrics(candidate, brick_pose, x_bounds, lateral_limit,
                          position_uncertainty):
    if len(x_bounds) != 2:
        raise InvalidEvidence("x_bounds requires two values")
    x_min, x_max = tuple(_finite(value, "x_bounds") for value in x_bounds)
    lateral_limit = _non_negative(lateral_limit, "lateral_limit")
    uncertainty = _non_negative(position_uncertainty, "position_uncertainty")
    if x_max <= x_min or lateral_limit <= 0.0:
        raise InvalidEvidence("observability envelope is invalid")

    forward, lateral, _relative_yaw = _relative_brick(candidate, brick_pose)
    near_margin = forward - uncertainty - x_min
    far_margin = x_max - forward - uncertainty
    forward_margin = min(near_margin, far_margin)
    lateral_margin = lateral_limit - abs(lateral) - uncertainty
    minimum_margin = min(forward_margin, lateral_margin)
    observable = minimum_margin >= 0.0

    half_x_span = (x_max - x_min) * 0.5
    normalized_margin = min(
        near_margin / half_x_span,
        far_margin / half_x_span,
        lateral_margin / lateral_limit,
    )
    observability_cost = 1.0 - _clamp_unit(normalized_margin)
    return ObservabilityMetrics(
        observable=observable,
        forward=forward,
        lateral=lateral,
        forward_margin=forward_margin,
        lateral_margin=lateral_margin,
        minimum_margin=minimum_margin,
        observability_cost=observability_cost,
    )


def _validate_evidence(evidence):
    if not isinstance(evidence, CandidateEvidence):
        raise InvalidEvidence("expected CandidateEvidence")
    if not isinstance(evidence.candidate, ApproachCandidate):
        raise InvalidEvidence("candidate is invalid")
    booleans = (
        evidence.navigation_supported,
        evidence.footprint_clear, evidence.plan_available,
        evidence.target_sweep_clear,
    )
    if any(value is not None and not isinstance(value, bool)
           for value in booleans):
        raise InvalidEvidence("hard-gate values must be booleans")
    if (evidence.manipulation is not None and
            not isinstance(evidence.manipulation, ManipulationMetrics)):
        raise InvalidEvidence("manipulation evidence is invalid")
    if (evidence.observability is not None and
            not isinstance(evidence.observability, ObservabilityMetrics)):
        raise InvalidEvidence("observability evidence is invalid")
    if (evidence.manipulation is not None and
            not isinstance(evidence.manipulation.reachable, bool)):
        raise InvalidEvidence("manipulation gate must be boolean")
    if (evidence.observability is not None and
            not isinstance(evidence.observability.observable, bool)):
        raise InvalidEvidence("observability gate must be boolean")
    if evidence.validated_path is not None:
        path = tuple(tuple(_finite(value, "validated_path") for value in pose)
                     for pose in evidence.validated_path)
        if not path or any(len(pose) != 3 for pose in path):
            raise InvalidEvidence("validated_path is malformed")
    if evidence.aerial is not None:
        # Local import avoids a module cycle: the independent evaluator reuses
        # this module's frozen path interpolation helper.
        from .aerial_evidence import AerialEvidence
        if not isinstance(evidence.aerial, AerialEvidence):
            raise InvalidEvidence("aerial evidence is invalid")
        aerial = evidence.aerial
        if not isinstance(aerial.hard_reject, bool):
            raise InvalidEvidence("aerial hard gate must be boolean")
        counts = (
            aerial.occupied_cell_count, aerial.free_cell_count,
            aerial.unknown_cell_count, aerial.outside_cell_count,
            aerial.path_pose_count, aerial.unique_cell_count,
            aerial.map_stamp_ns, aerial.transform_stamp_ns,
        )
        if any(not isinstance(value, int) or isinstance(value, bool) or value < 0
               for value in counts):
            raise InvalidEvidence("aerial counts/stamps are invalid")
        if aerial.map_stamp_ns <= 0 or aerial.transform_stamp_ns != aerial.map_stamp_ns:
            raise InvalidEvidence("aerial stamp binding is invalid")
        if (aerial.occupied_cell_count + aerial.free_cell_count +
                aerial.unknown_cell_count != aerial.unique_cell_count or
                aerial.outside_cell_count > aerial.unknown_cell_count or
                aerial.path_pose_count <= 0 or aerial.unique_cell_count <= 0):
            raise InvalidEvidence("aerial cell accounting is invalid")
        ratios = (
            aerial.occupied_ratio, aerial.free_ratio, aerial.unknown_ratio)
        if any(not 0.0 <= _finite(value, "aerial ratio") <= 1.0
               for value in ratios) or abs(sum(ratios) - 1.0) > 1e-6:
            raise InvalidEvidence("aerial ratios are invalid")
        if aerial.hard_reject:
            if (aerial.reason != "AERIAL_OCCUPIED" or
                    aerial.occupied_cell_count <= 0 or
                    aerial.aerial_adjustment is not None):
                raise InvalidEvidence("aerial occupied gate is inconsistent")
        else:
            adjustment = _finite(
                aerial.aerial_adjustment, "aerial adjustment")
            if not -0.05 - 1e-12 <= adjustment <= 0.10 + 1e-12:
                raise InvalidEvidence("aerial adjustment is outside bounds")


def evaluate_candidate(evidence, weights, path_length_scale,
                       require_aerial=False):
    _validate_evidence(evidence)
    if not isinstance(weights, ScoringWeights):
        raise InvalidEvidence("weights are invalid")
    path_length_scale = _finite(path_length_scale, "path_length_scale")
    if path_length_scale <= 0.0:
        raise InvalidEvidence("path_length_scale must be positive")

    required = (
        evidence.navigation_supported,
        evidence.footprint_clear, evidence.plan_available,
        evidence.path_length, evidence.initial_turn,
        evidence.target_sweep_clear, evidence.manipulation,
        evidence.observability,
    )
    reasons = []
    if evidence.navigation_supported is False:
        reasons.append("NAVIGATION_HEADING_UNSUPPORTED")
    if evidence.footprint_clear is False:
        reasons.append("FOOTPRINT_COLLISION")
    if evidence.plan_available is False:
        reasons.append("NO_GLOBAL_PLAN")
    if evidence.target_sweep_clear is False:
        reasons.append("TARGET_SWEEP_COLLISION")
    if (evidence.manipulation is not None and
            not evidence.manipulation.reachable):
        reasons.append("MANIPULATION_UNREACHABLE")
    if (evidence.observability is not None and
            not evidence.observability.observable):
        reasons.append("REFINE_NOT_OBSERVABLE")
    if any(value is None for value in required):
        reasons.append("EVIDENCE_MISSING")
    if reasons:
        return EvaluatedCandidate(
            evidence.candidate, False, None, tuple(reasons), {},
            evidence)
    if require_aerial and evidence.aerial is None:
        return EvaluatedCandidate(
            evidence.candidate, False, None,
            ("AERIAL_EVIDENCE_MISSING",), {}, evidence)
    if require_aerial and evidence.aerial.hard_reject:
        return EvaluatedCandidate(
            evidence.candidate, False, None,
            ("AERIAL_OCCUPIED",), {}, evidence)

    path_length = _non_negative(evidence.path_length, "path_length")
    initial_turn = _non_negative(evidence.initial_turn, "initial_turn")
    manipulation_cost = _unit_cost(
        evidence.manipulation.conditioning_cost,
        "manipulation.conditioning_cost")
    observability_cost = _unit_cost(
        evidence.observability.observability_cost,
        "observability.observability_cost")
    for value, name in (
            (evidence.manipulation.reach, "manipulation.reach"),
            (evidence.manipulation.lateral, "manipulation.lateral"),
            (evidence.manipulation.relative_yaw,
             "manipulation.relative_yaw"),
            (evidence.manipulation.reach_margin,
             "manipulation.reach_margin"),
            (evidence.manipulation.lateral_margin,
             "manipulation.lateral_margin"),
            (evidence.observability.forward, "observability.forward"),
            (evidence.observability.lateral, "observability.lateral"),
            (evidence.observability.minimum_margin,
             "observability.minimum_margin")):
        _finite(value, name)

    components = {
        "path": _clamp_unit(path_length / path_length_scale),
        "initial_turn": _clamp_unit(initial_turn / math.pi),
        "manipulation": manipulation_cost,
        "observability": observability_cost,
    }
    base_score = (
        weights.path * components["path"] +
        weights.initial_turn * components["initial_turn"] +
        weights.manipulation * components["manipulation"] +
        weights.observability * components["observability"] +
        evidence.candidate.priority * 1e-7)
    aerial_adjustment = 0.0
    if require_aerial:
        aerial_adjustment = _finite(
            evidence.aerial.aerial_adjustment, "aerial adjustment")
    final_score = base_score + aerial_adjustment
    return EvaluatedCandidate(
        evidence.candidate, True, final_score, tuple(), components, evidence,
        base_score=base_score,
        aerial_adjustment=aerial_adjustment,
        final_score=final_score)


def select_candidate(evidences, weights, path_length_scale,
                     require_aerial=False):
    evidence_tuple = tuple(evidences)
    if not evidence_tuple:
        raise InvalidEvidence("at least one candidate is required")
    evaluated = tuple(evaluate_candidate(
        evidence, weights, path_length_scale, require_aerial=require_aerial)
        for evidence in evidence_tuple)
    keys = {item.candidate.source_key for item in evaluated}
    if len(keys) != 1:
        raise InvalidEvidence("candidate source keys do not match")
    feasible = sorted(
        (item for item in evaluated if item.feasible),
        key=lambda item: (
            item.score, item.candidate.priority, item.candidate.identifier),
    )
    if not feasible:
        return SelectionResult(
            "REJECTED", "NO_TASK_FEASIBLE_CANDIDATE", None, evaluated)
    return SelectionResult("SELECTED", "TASK_FEASIBLE", feasible[0], evaluated)
