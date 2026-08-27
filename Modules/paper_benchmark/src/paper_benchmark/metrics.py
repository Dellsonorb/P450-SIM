"""Normalize frozen stack outputs into the S1 metrics schema."""

from __future__ import annotations

import copy
import math
from typing import Any, Dict, Mapping, Optional


SCIENTIFIC_FAILURES = {
    "PERCEPTION_FAILED", "NO_FEASIBLE_APPROACH", "NAVIGATION_FAILED",
    "REFINE_FAILED", "PLANNING_FAILED", "GRASP_FAILED", "LIFT_FAILED",
    "SAFETY_REJECTED",
}


def empty_metrics() -> Dict[str, Any]:
    return {
        "schema_version": 1,
        "trial_status": None,
        "perception": {
            "detection_success": None,
            "coarse_pose_error": None,
            "coarse_perception_time": None,
            "aerial_map": {
                "coverage": None,
                "free_ratio": None,
                "occupied_ratio": None,
                "unknown_ratio": None,
            },
            "p450_flight_time": None,
            "p450_flight_distance": None,
        },
        "navigation": {
            "approach_generation": None,
            "success": None,
            "xy_error": None,
            "yaw_error": None,
            "path_length": None,
            "time": None,
            "approach_selection_time": None,
            "candidate_count": None,
            "feasible_candidate_count": None,
        },
        "manipulation": {
            "refine_success": None,
            "refine_error": None,
            "planning_success": None,
            "grasp_success": None,
            "lift_height": None,
        },
        "end_to_end": {
            "retrieval_success": None,
            "total_task_time": None,
            "failure_stage": None,
        },
        "infrastructure": {
            "complete": None,
            "failure_reason": None,
            "acceptance_passed": None,
        },
    }


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _boolean(value: Any) -> Optional[bool]:
    return value if isinstance(value, bool) else None


def _error(value: Any) -> Optional[Dict[str, float]]:
    if not isinstance(value, Mapping):
        return None
    result = {}
    for key in ("xy", "z", "position", "yaw"):
        parsed = _finite(value.get(key))
        if parsed is not None:
            result[key] = parsed
    return result or None


def _path_length(trace: Any) -> Optional[float]:
    if not isinstance(trace, list) or len(trace) < 2:
        return None
    poses = []
    for sample in trace:
        pose = sample.get("pose") if isinstance(sample, Mapping) else None
        if not isinstance(pose, (list, tuple)) or len(pose) < 2:
            return None
        x, y = _finite(pose[0]), _finite(pose[1])
        if x is None or y is None:
            return None
        poses.append((x, y))
    return sum(math.hypot(right[0] - left[0], right[1] - left[1])
               for left, right in zip(poses, poses[1:]))


def _phase_time(history: Any, start_state: str, end_state: str) -> Optional[float]:
    if not isinstance(history, list):
        return None
    start = end = None
    for event in history:
        if not isinstance(event, Mapping):
            continue
        stamp = _finite(event.get("wall_elapsed"))
        if stamp is None:
            continue
        if event.get("state") == start_state and start is None:
            start = stamp
        if event.get("state") == end_state and start is not None:
            end = stamp
            break
    if start is None or end is None or end < start:
        return None
    return end - start


def _failure_stage(raw: Mapping[str, Any]) -> Optional[str]:
    if raw.get("end_to_end_success") is True:
        return None
    if raw.get("initial_detection_success") is not True:
        return "PERCEPTION_FAILED"
    approach = raw.get("approach_status") or {}
    reason = str(approach.get("reason", "")).upper()
    if "NO_TASK_FEASIBLE" in reason or "NO_FEASIBLE" in reason:
        return "NO_FEASIBLE_APPROACH"
    if any(token in reason for token in
           ("STALE", "INVALID", "TF_MISSING", "SAFETY", "COLLISION")):
        return "SAFETY_REJECTED"
    if raw.get("approach_success") is not True or raw.get("navigation_success") is not True:
        return "NAVIGATION_FAILED"
    if raw.get("refine_success") is not True:
        return "REFINE_FAILED"
    if raw.get("planning_success") is not True:
        return "PLANNING_FAILED"
    if raw.get("grasp_success") is not True:
        return "GRASP_FAILED"
    lift = _finite(raw.get("brick_lift"))
    if lift is None or lift < 0.10:
        return "LIFT_FAILED"
    legacy = str(raw.get("failure_stage", "")).lower()
    if "perception" in legacy or "initial_detection" in legacy:
        return "PERCEPTION_FAILED"
    return "SAFETY_REJECTED"


def normalize_task_aware(raw_result: Mapping[str, Any],
                         acceptance: Mapping[str, Any],
                         infrastructure: Mapping[str, Any]) -> Dict[str, Any]:
    raw = raw_result if isinstance(raw_result, Mapping) else {}
    metrics = empty_metrics()
    complete = infrastructure.get("complete") is True
    acceptance_passed = acceptance.get("passed") is True
    metrics["infrastructure"] = {
        "complete": complete,
        "failure_reason": infrastructure.get("reason"),
        "acceptance_passed": acceptance_passed,
    }
    if not complete:
        metrics["trial_status"] = "INFRASTRUCTURE_FAILED"
    elif raw.get("end_to_end_success") is True and acceptance_passed:
        metrics["trial_status"] = "SUCCESS"
    else:
        metrics["trial_status"] = "TASK_FAILED"

    aerial_map = raw.get("aerial_map") or {}
    metrics["perception"] = {
        "detection_success": _boolean(raw.get("initial_detection_success")),
        "coarse_pose_error": _error(raw.get("coarse_pose_error")),
        "coarse_perception_time": _finite(raw.get("coarse_perception_time")),
        "aerial_map": {
            key: _finite(aerial_map.get(key)) for key in
            ("coverage", "free_ratio", "occupied_ratio", "unknown_ratio")
        },
        "p450_flight_time": _finite(raw.get("p450_flight_time")),
        "p450_flight_distance": _finite(raw.get("p450_flight_distance")),
    }
    navigation_error = raw.get("navigation_error") or {}
    navigation_time = _finite(raw.get("navigation_time"))
    if navigation_time is None:
        navigation_time = _phase_time(
            raw.get("phase_history"), "COARSE_RELEASED", "M5_SOURCE_QUIESCED")
    metrics["navigation"] = {
        "approach_generation": _boolean(raw.get("approach_success")),
        "success": _boolean(raw.get("navigation_success")),
        "xy_error": _finite(navigation_error.get("xy")),
        "yaw_error": _finite(navigation_error.get("yaw")),
        "path_length": _path_length(raw.get("navigation_trace")),
        "time": navigation_time,
        "approach_selection_time": _finite(
            raw.get("approach_selection_time")),
        "candidate_count": _finite(
            (raw.get("approach_status") or {}).get("candidate_count")),
        "feasible_candidate_count": _finite(
            (raw.get("approach_status") or {}).get(
                "safe_candidate_count")),
    }
    metrics["manipulation"] = {
        "refine_success": _boolean(raw.get("refine_success")),
        "refine_error": _error(raw.get("ground_refine_pose_error")),
        "planning_success": _boolean(raw.get("planning_success")),
        "grasp_success": _boolean(raw.get("grasp_success")),
        "lift_height": _finite(raw.get("brick_lift")),
    }
    metrics["end_to_end"] = {
        "retrieval_success": _boolean(raw.get("end_to_end_success")),
        "total_task_time": _finite(raw.get("total_task_time")),
        "failure_stage": None if not complete else _failure_stage(raw),
    }
    stage = metrics["end_to_end"]["failure_stage"]
    if stage is not None and stage not in SCIENTIFIC_FAILURES:
        raise ValueError(f"invalid normalized failure stage: {stage}")
    return copy.deepcopy(metrics)
