#!/usr/bin/env python3
"""Render one immutable M5 Step 3 three-view scene."""

import argparse
import json
import math
import pathlib
import sys

import yaml


MODULES = pathlib.Path(__file__).resolve().parents[2]
GROUND_SCRIPTS = MODULES / "ground_aerial_benchmark" / "scripts"
TASK_SCRIPTS = pathlib.Path(__file__).resolve().parent
for scripts in (TASK_SCRIPTS, GROUND_SCRIPTS):
    if str(scripts) not in sys.path:
        sys.path.insert(0, str(scripts))

import render_m3_trial_inputs as shared_renderer  # noqa: E402
import render_m5_step2_trial_inputs as step2_renderer  # noqa: E402
from ground_aerial_benchmark.paper_scenarios import (  # noqa: E402
    load_paper_scenario,
)
from ground_aerial_benchmark.runtime_scenarios import (  # noqa: E402
    canonical_runtime_scenario_hash,
)
from ground_aerial_benchmark.scenarios import (  # noqa: E402
    load_benchmark_scenario,
)


CAMERA_YAW_BIAS = 0.22
# Cancel the camera-facing yaw bias for the axial LiDAR strip.  The final
# predefined view points due west along the Ground approach corridor; this is
# fixed geometry, not online NBV.
CORRIDOR_LIDAR_YAW_OFFSET = -CAMERA_YAW_BIAS
VIEWPOINT_TASK_OFFSETS = (
    ("north_center", 0.0, 1.80),
    ("north_east", 0.65, 1.70),
    # The Gazebo MID360 pattern produces a forward/downward ground strip, not
    # a nadir disc.  Holding east of the task and facing west observes the
    # corridor floor without a side wall occluding the strip.
    ("corridor_east", 3.05, 0.0),
)


def _load_step3_scenario(document):
    """Keep the LiDAR-shadow smoke outside M3.1 Ground O/T labels."""
    if document.get("id") != "single_view_shadow":
        return load_paper_scenario(document)
    obstacles = document.get("obstacles", [])
    if len(obstacles) != 1 or obstacles[0].get("role") != "occlusion":
        raise ValueError("single-view shadow requires one physical occluder")
    obstacle = obstacles[0]
    runtime = {
        "id": document["id"],
        "difficulty": "Medium",
        "bunker_pose": document["bunker_pose"],
        "brick_pose": document["brick_pose"],
        "p450_initial": document["p450_initial"],
        "viewpoint_world_pose": document["viewpoint_world_pose"],
        "viewpoint_command_pose": document["viewpoint_command_pose"],
        "occluder": {
            "model": obstacle["model"],
            "pose": obstacle["pose"],
            "size": obstacle["size"],
        },
    }
    return load_benchmark_scenario(runtime)


def _viewpoint_document(scenario):
    brick_x, brick_y = scenario.brick_pose[:2]
    p450_initial = scenario.p450_initial
    world_base = scenario.viewpoint_world_pose
    command_base = scenario.viewpoint_command_pose
    viewpoints = []
    world_poses = []
    for identifier, task_x, task_y in VIEWPOINT_TASK_OFFSETS:
        world_x = float(brick_x) + task_x
        world_y = float(brick_y) + task_y
        yaw = math.atan2(
            brick_y - world_y, brick_x - world_x
        ) + CAMERA_YAW_BIAS
        if identifier == "corridor_east":
            yaw += CORRIDOR_LIDAR_YAW_OFFSET
        world_poses.append([world_x, world_y, float(world_base[2]), yaw])
        viewpoints.append({
            "id": identifier,
            "position": [
                float(command_base[0]) + world_x - float(p450_initial[0]),
                float(command_base[1]) + world_y - float(p450_initial[1]),
                float(command_base[2]),
            ],
            "yaw": yaw,
        })
    return ({
        "arrival_tolerance": 0.20,
        "yaw_tolerance": 0.14,
        "settle_time": 1.5,
        "waypoint_timeout": 35.0,
        "sample_duration": 5.0,
        "max_settle_linear_speed": 0.10,
        "max_settle_angular_speed": 0.10,
        "takeoff_height": 1.5,
        "takeoff_tolerance": 0.25,
        "setup_timeout": 30.0,
        "takeoff_timeout": 30.0,
        "health_timeout": 1.5,
        "hold_after_last_sample": True,
        "viewpoints": viewpoints,
    }, world_poses)


def render(matrix_path, scenario_id, output):
    document = yaml.safe_load(matrix_path.read_text(encoding="utf-8"))
    matches = [item for item in document.get("scenarios", [])
               if item.get("id") == scenario_id]
    if len(matches) != 1:
        raise ValueError("M5 Step 3 scenario id not found exactly once")
    scenario_document = matches[0]
    scenario = _load_step3_scenario(scenario_document)
    output.mkdir(parents=True, exist_ok=True)

    aerial = shared_renderer._aerial_scenario(scenario)
    aerial["models"]["p450"] = "p450_D435i_mid360_0"
    preflight_max = step2_renderer._bind_m5_preflight_envelope(
        aerial, scenario
    )
    viewpoint, world_poses = _viewpoint_document(scenario)
    first = viewpoint["viewpoints"][0]
    aerial["viewpoint"] = {
        "id": first["id"],
        "world_pose": list(world_poses[0]),
        "command_pose": list(first["position"]) + [first["yaw"]],
    }

    if scenario_id == "corridor":
        traversal = step2_renderer._corridor_sdf(scenario)
    else:
        traversal = shared_renderer._traversal_sdf(scenario)
    files = {
        "scenario.yaml": yaml.safe_dump(
            scenario.as_document(), sort_keys=False),
        "aerial-scenario.yaml": yaml.safe_dump(aerial, sort_keys=False),
        "viewpoint.yaml": yaml.safe_dump(viewpoint, sort_keys=False),
        "world.sdf": step2_renderer._world(scenario) + "\n",
        "traversal-obstacle.sdf": traversal + "\n",
    }
    for name, contents in files.items():
        (output / name).write_text(contents, encoding="utf-8")
    return {
        "scenario_id": scenario.scenario_id,
        "condition": scenario_document["condition"],
        "scenario_hash": canonical_runtime_scenario_hash(scenario),
        "brick_pose": list(scenario.brick_pose),
        "p450_initial": list(scenario.p450_initial),
        "p450_model": "p450_D435i_mid360_0",
        "m5_preflight_approach_distance_max": preflight_max,
        "viewpoint_ids": [item[0] for item in VIEWPOINT_TASK_OFFSETS],
        "viewpoint_world_poses": world_poses,
        "hold_after_last_sample": True,
        "physical_shadow_screen": scenario_id == "single_view_shadow",
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrix", required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--output", required=True)
    arguments = parser.parse_args()
    payload = render(
        pathlib.Path(arguments.matrix), arguments.scenario_id,
        pathlib.Path(arguments.output))
    print(json.dumps(payload, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
