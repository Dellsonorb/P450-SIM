#!/usr/bin/env python3
import json
import pathlib
import sys
import time


root = pathlib.Path(sys.argv[1])
mode = sys.argv[2]
root.mkdir(parents=True, exist_ok=False)
if mode == "fail":
    raise SystemExit(7)
time.sleep(0.1)
result = {
    "infrastructure_complete": True,
    "initial_detection_success": True,
    "coarse_pose_error": {"xy": 0.01, "z": 0.001,
                          "position": 0.01005, "yaw": 0.01},
    "coarse_perception_time": 1.0,
    "approach_success": True,
    "navigation_success": True,
    "navigation_error": {"xy": 0.02, "yaw": 0.02},
    "refine_success": True,
    "ground_refine_pose_error": {"xy": 0.002, "z": 0.001,
                                 "position": 0.0022, "yaw": 0.01},
    "planning_success": True,
    "grasp_success": True,
    "brick_lift": 0.14,
    "end_to_end_success": True,
    "total_task_time": 8.0,
    "failure_stage": "",
}
(root / "result.json").write_text(json.dumps(result) + "\n")
scientific_failure = mode == "scientific_fail"
if scientific_failure:
    result.update({
        "refine_success": False,
        "planning_success": False,
        "grasp_success": False,
        "brick_lift": 0.0,
        "end_to_end_success": False,
        "failure_stage": "refine_failed",
    })
    (root / "result.json").write_text(json.dumps(result) + "\n")
(root / "acceptance.json").write_text(json.dumps({
    "passed": not scientific_failure,
    "checks": {"physical_lift": not scientific_failure},
}) + "\n")
raise SystemExit(1 if scientific_failure else 0)
