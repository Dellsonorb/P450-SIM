#!/usr/bin/env python3
"""Fail-closed verifier for one directed M5 Step 2 runtime trial."""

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
    if not isinstance(document, dict):
        return None
    try:
        return (int(document["measurement_stamp_secs"]),
                int(document["measurement_stamp_nsecs"]),
                int(document["source_seq"]))
    except (KeyError, TypeError, ValueError):
        try:
            return (int(document["secs"]), int(document["nsecs"]),
                    int(document["seq"]))
        except (KeyError, TypeError, ValueError):
            return None


def _aerial_documents(terminal):
    return [item for item in terminal.get("candidates", [])
            if isinstance(item.get("aerial"), dict)]


def _validate_candidate_audit(terminal, matched_stamps):
    if terminal.get("decision_mode") != "m5_task_aware":
        raise ValueError("terminal decision did not use m5_task_aware")
    candidates = terminal.get("candidates")
    if not isinstance(candidates, list) or len(candidates) < 4:
        raise ValueError("multiple M4 candidates were not evaluated")
    evaluated = 0
    occupied = 0
    for candidate in candidates:
        aerial = candidate.get("aerial")
        if not isinstance(aerial, dict):
            raise ValueError("candidate aerial audit missing")
        if aerial.get("state") == "NOT_EVALUATED_GROUND_REJECTED":
            continue
        evaluated += 1
        required = (
            "occupied_cell_count", "free_cell_count", "unknown_cell_count",
            "occupied_ratio", "free_ratio", "unknown_ratio",
            "map_stamp_ns", "status_stamp_ns", "pair_key_exact",
            "task_center_error", "reason", "hard_reject",
        )
        if any(name not in aerial for name in required):
            raise ValueError("candidate aerial evidence is incomplete")
        counts = [int(aerial[name]) for name in (
            "occupied_cell_count", "free_cell_count", "unknown_cell_count")]
        ratios = [float(aerial[name]) for name in (
            "occupied_ratio", "free_ratio", "unknown_ratio")]
        if (any(value < 0 for value in counts) or
                not all(math.isfinite(value) and 0.0 <= value <= 1.0
                        for value in ratios) or
                abs(sum(ratios) - 1.0) > 1e-6 or
                aerial.get("pair_key_exact") is not True or
                int(aerial["status_stamp_ns"]) !=
                int(aerial["map_stamp_ns"]) or
                float(aerial["task_center_error"]) > 0.25):
            raise ValueError("candidate aerial evidence is inconsistent")
        if aerial.get("reason") == "AERIAL_OCCUPIED":
            occupied += 1
            if (not aerial.get("hard_reject") or
                    counts[0] <= 0 or candidate.get("feasible") or
                    candidate.get("score") is not None):
                raise ValueError("AERIAL_OCCUPIED was not a hard gate")
        elif candidate.get("feasible"):
            base_score = float(candidate["base_score"])
            adjustment = float(candidate["aerial_adjustment"])
            final_score = float(candidate["final_score"])
            if (not -0.05 - 1e-9 <= adjustment <= 0.10 + 1e-9 or
                    abs(base_score + adjustment - final_score) > 1e-9 or
                    abs(float(candidate["score"]) - final_score) > 1e-9):
                raise ValueError("separate aerial adjustment audit is invalid")
    if evaluated <= 0:
        raise ValueError("no candidate consumed aerial evidence")
    return occupied


def validate(root, scenario_id, expectation, launch_exit_code):
    if launch_exit_code != 0:
        raise ValueError("M5 Step 2 launch did not exit cleanly")
    provenance = _read(root / "provenance.json")
    result = _read(root / "result.json")
    m4 = _read(root / "m4-audit.json")
    m5 = _read(root / "m5-audit.json")
    if (result.get("scenario_id") != scenario_id or
            provenance.get("scenario_id") != scenario_id or
            result.get("scenario_hash") != provenance.get("scenario_hash")):
        raise ValueError("scenario identity/geometry mismatch")
    if (not provenance.get("downstream_source_hash") or
            result.get("downstream_source_hash") !=
            provenance.get("downstream_source_hash")):
        raise ValueError("downstream source provenance mismatch")
    if not result.get("infrastructure_complete"):
        raise ValueError("trial infrastructure incomplete")
    traversal_audit = result.get("traversal_obstacle_audit") or {}
    if traversal_audit.get("required") and not (
            traversal_audit.get("clear_costmaps_called") is True and
            traversal_audit.get("costmap_updated_after_spawn") is True and
            traversal_audit.get("ground_costmap_role") ==
            "INDEPENDENT_FINAL_SAFETY_GATE"):
        raise ValueError("Ground costmap staged-obstacle audit is incomplete")
    if m4.get("state") != "RECORDED" or m5.get("state") != "RECORDED":
        raise ValueError("runtime audit missing")
    if not m4.get("source_key_consistent"):
        raise ValueError("source_key_consistent is false")
    if _source_key(result.get("source_key")) != _source_key(m4.get("source_key")):
        raise ValueError("M1/Bridge/Ground source keys differ")
    matched_stamps = set(int(value) for value in
                         m5.get("matched_pair_stamps_ns", []))
    if not matched_stamps or not (result.get("m5_exact_pair") or {}).get(
            "exact_pair"):
        raise ValueError("exact M5 map/status pair missing")
    terminal = m5.get("terminal_feasibility") or {}
    occupied_rejections = _validate_candidate_audit(terminal, matched_stamps)

    approach_count = len(m4.get("approach_pose_history", []))
    navigation_count = int(m4.get("move_base_goal_count", -1))
    arm_count = int(m4.get("arm_goal_count", -1))
    landing = result.get("p450_landing") or {}
    if not (
            landing.get("abort_success") is True and
            landing.get("sensor_quiesce_success") is True and
            landing.get("mode") ==
            "SAFE_LAND_AND_SENSOR_QUIESCE_BEFORE_GROUND_HANDOFF"):
        raise ValueError("P450 landing/sensor quiescence audit is invalid")
    if expectation == "e2e_success":
        accepted = bool(
            result.get("navigation_success") is True and
            result.get("refine_success") is True and
            result.get("grasp_success") is True and
            result.get("end_to_end_success") is True and
            float(result.get("brick_lift", -1.0)) >= 0.10 and
            approach_count == 1 and navigation_count == 1 and arm_count > 0 and
            terminal.get("state") == "SELECTED")
        if scenario_id in ("side_obstacle", "corridor") and \
                occupied_rejections <= 0:
            accepted = False
    elif expectation == "safe_reject":
        accepted = bool(
            terminal.get("state") == "REJECTED" and
            occupied_rejections > 0 and m4.get("safe_reject") is True and
            approach_count == 0 and navigation_count == 0 and arm_count == 0 and
            result.get("navigation_success") is False and
            result.get("refine_success") is False and
            result.get("grasp_success") is False)
    else:
        raise ValueError("unknown M5 Step 2 expectation")
    if not accepted:
        raise ValueError("M5 Step 2 expectation not met: " + expectation)

    artifacts = {}
    names = (
        "provenance.json", "result.json", "m4-audit.json", "m5-audit.json",
        "m32-diagnostics.json", "scenario.yaml", "aerial-scenario.yaml",
        "viewpoint.yaml", "world.sdf", "traversal-obstacle.sdf",
        "render.json", "runtime.log", "overlay-verified.json",
        "overlay-manifest.json", "plugin/libm5_aerial_sensor_quiescer.so",
    )
    for name in names:
        path = root / name
        if not path.is_file():
            raise ValueError("missing M5 artifact: " + name)
        artifacts[name] = _sha256(path)
    return {
        "state": "VERIFIED",
        "accepted": True,
        "scenario_id": scenario_id,
        "expectation": expectation,
        "candidate_count": len(terminal.get("candidates", [])),
        "aerial_occupied_rejection_count": occupied_rejections,
        "selected_candidate": terminal.get("selected_candidate"),
        "matched_pair_count": len(matched_stamps),
        "source_key": result.get("source_key"),
        "move_base_goal_count": navigation_count,
        "arm_goal_count": arm_count,
        "navigation_success": result.get("navigation_success"),
        "refine_success": result.get("refine_success"),
        "grasp_success": result.get("grasp_success"),
        "end_to_end_success": result.get("end_to_end_success"),
        "brick_lift": result.get("brick_lift"),
        "p450_landing": result.get("p450_landing"),
        "traversal_obstacle_audit": traversal_audit,
        "git_head": provenance.get("git_head"),
        "package_source_sha256": provenance.get("package_source_sha256"),
        "m5_mapper_tree": provenance.get("m5_mapper_tree"),
        "ground_authority_commit": provenance.get("ground_authority_commit"),
        "ground_commit": provenance.get("ground_commit"),
        "ground_source_sha256": provenance.get("ground_source_sha256"),
        "downstream_source_hash": provenance.get("downstream_source_hash"),
        "artifact_sha256": artifacts,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--expectation", required=True)
    parser.add_argument("--launch-exit-code", type=int, required=True)
    arguments = parser.parse_args()
    root = pathlib.Path(arguments.run_dir).resolve()
    manifest = validate(
        root, arguments.scenario_id, arguments.expectation,
        arguments.launch_exit_code)
    (root / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
