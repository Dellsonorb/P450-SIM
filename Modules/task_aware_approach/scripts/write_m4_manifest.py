#!/usr/bin/env python3
"""Validate and bind one directed M4 smoke trial to its tested source."""

import argparse
import hashlib
import json
import math
import pathlib


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path):
    digest = hashlib.sha256()
    digest.update(path.read_bytes())
    return digest.hexdigest()


def _source_key(document):
    if set(document) >= {"secs", "nsecs", "seq"}:
        return (int(document["secs"]), int(document["nsecs"]),
                int(document["seq"]))
    return (int(document["measurement_stamp_secs"]),
            int(document["measurement_stamp_nsecs"]),
            int(document["source_seq"]))


def _arrived(audit):
    return any(item.get("state") == "ARRIVED"
               for item in audit["approach_status_history"])


def _candidate(audit, identifier):
    terminal = audit.get("terminal_feasibility") or {}
    return next((item for item in terminal.get("candidates", [])
                 if item.get("id") == identifier), None)


def _pose_matches(selected, observed, expected_frame, tolerance=1e-6):
    if not isinstance(selected, dict) or not isinstance(observed, dict):
        return False
    pose = selected.get("pose", {})
    position = observed.get("position", [])
    orientation = observed.get("orientation", [])
    if (str(observed.get("frame_id", "")).lstrip("/") !=
            str(expected_frame).lstrip("/") or
            len(position) != 3 or len(orientation) != 4):
        return False
    try:
        position = tuple(float(value) for value in position)
        quaternion = tuple(float(value) for value in orientation)
        expected = (float(pose["x"]), float(pose["y"]),
                    float(pose["yaw"]))
    except (KeyError, TypeError, ValueError):
        return False
    if (not all(math.isfinite(value)
                for value in position + quaternion + expected) or
            abs(position[2]) > tolerance or
            abs(quaternion[0]) > tolerance or
            abs(quaternion[1]) > tolerance or
            abs(math.sqrt(sum(value * value for value in quaternion)) - 1.0) >
            tolerance):
        return False
    yaw = 2.0 * math.atan2(quaternion[2], quaternion[3])
    yaw_error = (expected[2] - yaw + math.pi) % (2.0 * math.pi) - math.pi
    return bool(abs(expected[0] - position[0]) <= tolerance and
                abs(expected[1] - position[1]) <= tolerance and
                abs(yaw_error) <= tolerance)


def validate(root, expectation, launch_exit_code):
    if launch_exit_code != 0:
        raise ValueError("M4 launch did not exit cleanly")
    provenance = _read(root / "provenance.json")
    result = _read(root / "result.json")
    audit = _read(root / "m4-audit.json")
    if result.get("scenario_id") != provenance.get("scenario_id"):
        raise ValueError("scenario identity mismatch")
    if result.get("scenario_hash") != provenance.get("scenario_hash"):
        raise ValueError("scenario geometry mismatch")
    if not result.get("infrastructure_complete"):
        raise ValueError("trial infrastructure incomplete")
    if audit.get("state") != "RECORDED":
        raise ValueError("M4 monitor record missing")
    if _source_key(result["source_key"]) != _source_key(audit["source_key"]):
        raise ValueError("M4 source key differs from released aerial pose")
    if not audit.get("source_key_consistent"):
        raise ValueError("M4 lifecycle source key is inconsistent")
    if not audit.get("relay_key_consistent"):
        raise ValueError("Ground-restamped source key was not restored")

    approach_poses = audit.get("approach_pose_history", [])
    move_base_goals = audit.get("move_base_goals", [])

    if expectation == "arrived":
        accepted = bool(
            _arrived(audit) and result.get("navigation_success") is True and
            len(approach_poses) == 1 and len(move_base_goals) == 1)
    elif expectation == "e2e_success":
        accepted = bool(
            _arrived(audit) and result.get("end_to_end_success") is True and
            float(result.get("brick_lift", -1.0)) >= 0.10 and
            len(approach_poses) == 1 and len(move_base_goals) == 1)
    elif expectation == "safe_reject":
        accepted = bool(
            audit.get("safe_reject") is True and
            audit.get("move_base_goal_count") == 0 and
            audit.get("arm_goal_count") == 0 and
            len(approach_poses) == 0 and
            result.get("navigation_success") is False)
    else:
        raise ValueError("unknown M4 expectation")
    if not accepted:
        raise ValueError("M4 expectation not met: " + expectation)

    if expectation != "safe_reject":
        selected = audit.get("selected_candidate")
        target_frame = (audit.get("terminal_feasibility") or {}).get(
            "target_frame", "")
        if (not _pose_matches(selected, approach_poses[0], target_frame) or
                not _pose_matches(selected, move_base_goals[0], target_frame)):
            raise ValueError("selected/approach/action goal geometry mismatch")

    if result["scenario_id"] == "direct_blocked_side_open":
        selected = audit.get("selected_candidate") or {}
        direct = _candidate(audit, "direct")
        if selected.get("id") == "direct" or direct is None or direct.get("feasible"):
            raise ValueError("direct blocker did not force an alternate candidate")

    artifacts = {}
    for name in (
            "provenance.json", "result.json", "m4-audit.json",
            "m32-diagnostics.json", "scenario.yaml", "aerial-scenario.yaml",
            "viewpoint.yaml", "world.sdf", "traversal-obstacle.sdf",
            "runtime.log"):
        path = root / name
        if not path.is_file():
            raise ValueError("missing M4 artifact: " + name)
        artifacts[name] = _sha256(path)
    return {
        "state": "VERIFIED",
        "scenario_id": result["scenario_id"],
        "expectation": expectation,
        "accepted": True,
        "source_key": result["source_key"],
        "selected_candidate": audit.get("selected_candidate"),
        "move_base_goal_count": audit["move_base_goal_count"],
        "approach_pose_count": len(approach_poses),
        "arm_goal_count": audit["arm_goal_count"],
        "navigation_success": result["navigation_success"],
        "refine_success": result["refine_success"],
        "grasp_success": result["grasp_success"],
        "end_to_end_success": result["end_to_end_success"],
        "brick_lift": result["brick_lift"],
        "m4_git_head": provenance["m4_git_head"],
        "m4_package_tree": provenance["m4_package_tree"],
        "ground_commit": provenance["ground_commit"],
        "artifacts": artifacts,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--expectation", required=True)
    parser.add_argument("--launch-exit-code", type=int, required=True)
    arguments = parser.parse_args()
    root = pathlib.Path(arguments.run_dir).resolve()
    manifest = validate(root, arguments.expectation, arguments.launch_exit_code)
    (root / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
