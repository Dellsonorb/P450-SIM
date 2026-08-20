"""Pure aggregation for the bounded M2 Step 3 complete-task matrix."""

import collections
import math
import statistics


STAGES = (
    "aerial_perception", "bridge", "navigation", "refine",
    "planning", "grasp", "lift", "landing",
)


def _finite_number(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def _stage_flags(result):
    quality = result.get("m1_quality") or {}
    bridge = result.get("bridge_status") or {}
    return {
        "aerial_perception": bool(
            result.get("m1_pose") and quality.get("state") == "VALID"
            and result.get("aerial_rgb_frames", 0) > 0
            and result.get("aerial_depth_frames", 0) > 0),
        "bridge": bool(
            bridge.get("state") == "PUBLISHED"
            and result.get("source_keys_match") is True
            and result.get("measurement_stamp_preserved") is True),
        "navigation": bool(
            "ARRIVED" in result.get("approach_history", [])
            and result.get("stable_stop") is True
            and result.get("navigation_error") is not None),
        "refine": bool(
            result.get("refine_success") is True
            and result.get("ground_point_count", 0) > 0
            and result.get("ground_refine_pose_error") is not None),
        "planning": result.get("planning_success") is True,
        "grasp": result.get("grasp_success") is True,
        "lift": bool(
            result.get("physical_lift_success") is True
            and result.get("lift_distance", 0.0) >= 0.10),
        "landing": result.get("p450_landed") is True,
    }


def _failure_type(trial):
    result = trial.get("result") or {}
    failure = str(result.get("failure", "")).strip()
    if "AG95 close failed" in failure:
        return "PICKING:AG95_CLOSE_FAILED"
    if failure:
        stage = failure.split(":", 1)[0].strip().upper() or "UNKNOWN"
        return stage + ":FAILED"
    if trial.get("exit_code") != 0:
        return "LAUNCH:NONZERO_EXIT"
    return "UNKNOWN:FAILED"


def _nested(result, *path):
    value = result
    for key in path:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    return value


def summarize_matrix(trials, expected_count):
    """Return fail-closed rates, errors and worst cases for 4--6 trials."""
    if expected_count < 4 or expected_count > 6:
        raise ValueError("M2 Step 3 matrix must contain 4--6 trials")
    if len(trials) != expected_count:
        raise ValueError("matrix trial count does not match expectation")
    scenario_ids = [str(trial.get("scenario_id", "")) for trial in trials]
    if any(not item for item in scenario_ids) or len(set(scenario_ids)) != len(
            scenario_ids):
        raise ValueError("matrix scenario ids must be nonempty and unique")

    stage_counts = dict((stage, 0) for stage in STAGES)
    e2e = []
    failure_types = collections.Counter()
    trial_documents = []
    for scenario_id, trial in zip(scenario_ids, trials):
        result = trial.get("result") or {}
        flags = _stage_flags(result)
        for stage in STAGES:
            stage_counts[stage] += int(flags[stage])
        manifest = trial.get("manifest") or {}
        passed = bool(
            trial.get("exit_code") == 0
            and manifest.get("acceptance_passed") is True
            and result.get("success") is True
            and result.get("terminal_state") == "SUCCESS"
            and all(flags.values()))
        e2e.append(passed)
        if not passed:
            failure_types[_failure_type(trial)] += 1
        trial_documents.append({
            "scenario_id": scenario_id,
            "exit_code": trial.get("exit_code"),
            "terminal_state": result.get("terminal_state"),
            "failure": result.get("failure", ""),
            "stage_success": flags,
            "end_to_end_success": passed,
        })

    metric_paths = {
        "aerial_position": ("aerial_pose_error", "position"),
        "aerial_xy": ("aerial_pose_error", "xy"),
        "aerial_z": ("aerial_pose_error", "z"),
        "aerial_yaw": ("aerial_pose_error", "yaw"),
        "ground_refine_position": ("ground_refine_pose_error", "position"),
        "ground_refine_xy": ("ground_refine_pose_error", "xy"),
        "ground_refine_z": ("ground_refine_pose_error", "z"),
        "ground_refine_yaw": ("ground_refine_pose_error", "yaw"),
        "navigation_xy": ("navigation_error", "xy"),
        "navigation_yaw": ("navigation_error", "yaw"),
        "lift_distance": ("lift_distance",),
        "task_duration": ("task_duration",),
    }
    errors = {}
    worst_cases = {}
    for name, path in metric_paths.items():
        values = []
        for scenario_id, trial in zip(scenario_ids, trials):
            value = _nested(trial.get("result") or {}, *path)
            if _finite_number(value):
                values.append((scenario_id, float(value)))
        if not values:
            errors[name] = None
            worst_cases[name] = None
            continue
        numeric = [value for _scenario_id, value in values]
        errors[name] = {
            "count": len(numeric),
            "mean": sum(numeric) / len(numeric),
            "median": statistics.median(numeric),
            "max": max(numeric),
            "min": min(numeric),
        }
        # For lift, the minimum is the safety-worst case.  All error and time
        # metrics use the maximum as their worst case.
        selector = min if name == "lift_distance" else max
        worst_value = selector(numeric)
        worst_cases[name] = next(
            scenario_id for scenario_id, value in values
            if value == worst_value)

    denominator = float(expected_count)
    return {
        "expected_count": expected_count,
        "trial_count": len(trials),
        "acceptance_passed": all(e2e),
        "end_to_end_success_count": sum(int(value) for value in e2e),
        "end_to_end_success_rate": sum(int(value) for value in e2e) /
        denominator,
        "stage_success_counts": stage_counts,
        "stage_success_rates": dict(
            (stage, stage_counts[stage] / denominator) for stage in STAGES),
        "failure_types": dict(sorted(failure_types.items())),
        "errors": errors,
        "worst_cases": worst_cases,
        "trials": trial_documents,
    }
