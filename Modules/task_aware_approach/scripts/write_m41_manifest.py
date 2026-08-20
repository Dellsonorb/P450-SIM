#!/usr/bin/env python3
"""Validate one paired M4.1 trial and bind it to frozen sources."""

import argparse
import hashlib
import json
import math
import pathlib


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _yaw(document):
    quaternion = document.get("orientation", [])
    if len(quaternion) != 4:
        raise ValueError("pose quaternion missing")
    return 2.0 * math.atan2(float(quaternion[2]), float(quaternion[3]))


def _observed_pose_matches(left, right, tolerance=1e-6):
    if (not isinstance(left, dict) or not isinstance(right, dict) or
            str(left.get("frame_id", "")).lstrip("/") !=
            str(right.get("frame_id", "")).lstrip("/")):
        return False
    try:
        left_position = tuple(float(value) for value in left["position"])
        right_position = tuple(float(value) for value in right["position"])
        values = left_position + right_position + (_yaw(left), _yaw(right))
    except (KeyError, TypeError, ValueError):
        return False
    if len(left_position) != 3 or len(right_position) != 3 or \
            not all(math.isfinite(value) for value in values):
        return False
    yaw_error = (values[-2] - values[-1] + math.pi) % (2.0 * math.pi) - math.pi
    return bool(max(abs(a - b) for a, b in
                    zip(left_position, right_position)) <= tolerance and
                abs(yaw_error) <= tolerance)


def _m4_selected_matches(selected, observed, tolerance=1e-6):
    if not isinstance(selected, dict) or not isinstance(observed, dict):
        return False
    pose = selected.get("pose", {})
    try:
        expected = (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
        actual = tuple(float(value) for value in observed["position"][:2]) + \
            (_yaw(observed),)
    except (KeyError, TypeError, ValueError):
        return False
    yaw_error = (expected[2] - actual[2] + math.pi) % \
        (2.0 * math.pi) - math.pi
    return bool(abs(expected[0] - actual[0]) <= tolerance and
                abs(expected[1] - actual[1]) <= tolerance and
                abs(yaw_error) <= tolerance)


def _evaluate_expectation(expectation, observed, errors):
    errors = list(errors)
    if expectation not in observed:
        raise ValueError("unknown M4.1 expectation")
    if not observed[expectation]:
        errors.append("EXPECTATION_NOT_MET:" + expectation)
    return not errors, errors


def validate(root, approach_mode, expectation, launch_exit_code):
    if launch_exit_code != 0:
        raise ValueError("M4.1 launch did not exit cleanly")
    provenance = _read(root / "provenance.json")
    result = _read(root / "result.json")
    audit = _read(root / "m41-audit.json")
    if provenance.get("approach_mode") != approach_mode or \
            audit.get("approach_mode") != approach_mode:
        raise ValueError("approach mode mismatch")
    if result.get("scenario_id") != provenance.get("scenario_id") or \
            result.get("scenario_hash") != provenance.get("scenario_hash"):
        raise ValueError("scenario identity or geometry mismatch")
    if not result.get("infrastructure_complete"):
        raise ValueError("trial infrastructure incomplete")
    if not result.get("initial_detection_success"):
        raise ValueError("P450 coarse perception did not succeed")
    if result.get("coarse_publish_count") != 1:
        raise ValueError("coarse source was not one-shot")
    if audit.get("state") != "RECORDED":
        raise ValueError("M4.1 audit missing")

    poses = audit.get("approach_pose_history", [])
    goals = audit.get("move_base_goals", [])
    arm_goals = audit.get("arm_goals", [])
    if len(poses) != len(goals):
        raise ValueError("approach/action goal count mismatch")
    if poses and not _observed_pose_matches(poses[0], goals[0]):
        raise ValueError("approach pose differs from move_base action goal")
    if approach_mode == "task_aware" and poses and not _m4_selected_matches(
            audit.get("selected_candidate"), poses[0]):
        raise ValueError("M4 selection differs from downstream goal")

    e2e = bool(
        result.get("navigation_success") is True and
        result.get("refine_success") is True and
        result.get("planning_success") is True and
        result.get("grasp_success") is True and
        result.get("end_to_end_success") is True and
        float(result.get("brick_lift", -1.0)) >= 0.10 and
        len(poses) == 1 and len(goals) == 1 and len(arm_goals) > 0)
    baseline_failure = bool(
        approach_mode == "pose_only" and
        result.get("navigation_success") is False and
        result.get("end_to_end_success") is False and
        result.get("failure_stage") == "navigation_failed" and
        not arm_goals)
    safe_reject = bool(
        audit.get("safe_reject") is True and not poses and not goals and
        not arm_goals and result.get("navigation_success") is False and
        result.get("end_to_end_success") is False)
    observed = {
        "e2e_success": e2e,
        "baseline_approach_failure": baseline_failure,
        "safe_reject": safe_reject,
    }

    role = provenance.get("scenario_role")
    selected = audit.get("selected_candidate")
    rejections = audit.get("candidate_rejections", [])
    contract_errors = []
    if approach_mode == "task_aware" and role == "benefit":
        direct = next((item for item in rejections
                       if item.get("id") == "direct"), None)
        if not selected or selected.get("id") == "direct" or direct is None:
            contract_errors.append("DIRECT_NOT_REJECTED_OR_ALTERNATE_NOT_SELECTED")
    accepted, contract_errors = _evaluate_expectation(
        expectation, observed, contract_errors)

    artifacts = {}
    for name in (
            "provenance.json", "result.json", "m41-audit.json",
            "m32-diagnostics.json", "scenario.yaml", "aerial-scenario.yaml",
            "viewpoint.yaml", "world.sdf", "traversal-obstacle.sdf",
            "runtime.log"):
        path = root / name
        if not path.is_file():
            raise ValueError("missing M4.1 artifact: " + name)
        artifacts[name] = _sha256(path)
    return {
        "state": "VERIFIED",
        "accepted": accepted,
        "contract_errors": contract_errors,
        "scenario_id": result["scenario_id"],
        "scenario_role": role,
        "scenario_hash": result["scenario_hash"],
        "approach_mode": approach_mode,
        "expectation": expectation,
        "initial_detection_success": result["initial_detection_success"],
        "coarse_pose_error": result.get("coarse_pose_error"),
        "selected_candidate": selected,
        "candidate_rejections": rejections,
        "navigation_success": result["navigation_success"],
        "navigation_error": result.get("navigation_error"),
        "refine_success": result["refine_success"],
        "ground_refine_pose_error": result.get("ground_refine_pose_error"),
        "planning_success": result["planning_success"],
        "grasp_success": result["grasp_success"],
        "end_to_end_success": result["end_to_end_success"],
        "brick_lift": result["brick_lift"],
        "failure_stage": result["failure_stage"],
        "total_task_time": result["total_task_time"],
        "safe_reject": safe_reject,
        "approach_pose": poses[0] if poses else None,
        "approach_pose_count": len(poses),
        "move_base_goal_count": len(goals),
        "arm_goal_count": len(arm_goals),
        "m41_git_head": provenance["m41_git_head"],
        "m4_algorithm_git_head": provenance["m4_algorithm_git_head"],
        "m4_algorithm_source_hash": provenance["m4_algorithm_source_hash"],
        "frozen_parameter_sha256": provenance["frozen_parameter_sha256"],
        "common_downstream_source_hash": provenance[
            "common_downstream_source_hash"],
        "p450_source_hash": provenance["p450_source_hash"],
        "ground_authority_commit": provenance["ground_authority_commit"],
        "ground_commit": provenance["ground_commit"],
        "artifacts": artifacts,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--approach-mode", required=True)
    parser.add_argument("--expectation", required=True)
    parser.add_argument("--launch-exit-code", type=int, required=True)
    arguments = parser.parse_args()
    root = pathlib.Path(arguments.run_dir).resolve()
    manifest = validate(root, arguments.approach_mode,
                        arguments.expectation, arguments.launch_exit_code)
    (root / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0 if manifest["accepted"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
