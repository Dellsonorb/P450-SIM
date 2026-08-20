#!/usr/bin/env python3
"""Render one canonical M3 scene into Ground and aerial runtime inputs."""

import argparse
import json
import pathlib
import xml.etree.ElementTree as ET

import yaml

from ground_aerial_benchmark.runtime_scenarios import (
    canonical_runtime_scenario_hash as canonical_scenario_hash,
    load_runtime_matrix,
)


def _obstacles(scenario):
    if hasattr(scenario, "obstacles"):
        return scenario.obstacles
    return (() if scenario.occluder is None else (scenario.occluder,))


def _append_obstacle(parent, obstacle, include_pose):
    model = ET.SubElement(parent, "model", name=obstacle.model)
    ET.SubElement(model, "static").text = "true"
    if include_pose:
        ET.SubElement(model, "pose").text = "{} {} {} 0 0 {}".format(
            *obstacle.pose)
    link = ET.SubElement(model, "link", name="occluder_link")
    for kind in ("collision", "visual"):
        item = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(item, "geometry")
        box = ET.SubElement(geometry, "box")
        ET.SubElement(box, "size").text = "{} {} {}".format(
            *obstacle.size)
        if kind == "visual":
            material = ET.SubElement(item, "material")
            ET.SubElement(material, "ambient").text = "0.25 0.28 0.32 1"
            ET.SubElement(material, "diffuse").text = "0.38 0.42 0.48 1"


def _world(scenario):
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="m3_benchmark_world")
    for model in ("sun", "ground_plane"):
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "uri").text = "model://" + model
    gui = ET.SubElement(world, "gui", fullscreen="0")
    camera = ET.SubElement(gui, "camera", name="m3_overview")
    ET.SubElement(camera, "pose").text = "3.8 -5.5 3.5 0 0.55 2.05"
    ET.SubElement(camera, "view_controller").text = "orbit"
    for obstacle in _obstacles(scenario):
        if getattr(obstacle, "role", "occlusion") != "traversal":
            _append_obstacle(world, obstacle, include_pose=True)
    physics = ET.SubElement(
        world, "physics", name="default_physics", default="1", type="ode")
    ET.SubElement(physics, "max_step_size").text = "0.004"
    ET.SubElement(physics, "real_time_factor").text = "1.0"
    ET.SubElement(physics, "real_time_update_rate").text = "250"
    ode = ET.SubElement(physics, "ode")
    solver = ET.SubElement(ode, "solver")
    ET.SubElement(solver, "type").text = "quick"
    ET.SubElement(solver, "iters").text = "50"
    ET.SubElement(solver, "sor").text = "1.3"
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True)


def _traversal_sdf(scenario):
    obstacles = [item for item in _obstacles(scenario)
                 if getattr(item, "role", "occlusion") == "traversal"]
    if len(obstacles) > 1:
        raise ValueError("one staged traversal obstacle is supported")
    sdf = ET.Element("sdf", version="1.6")
    if obstacles:
        _append_obstacle(sdf, obstacles[0], include_pose=False)
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True)


def _aerial_scenario(scenario):
    return {
        "scenario_id": scenario.scenario_id,
        "models": {"bunker": "bunker_aubo", "brick": "brick",
                   "p450": "p450_D435i_0"},
        "bunker_pose": list(scenario.bunker_pose),
        "brick_pose": list(scenario.brick_pose),
        "p450_initial": list(scenario.p450_initial),
        "viewpoint": {
            "id": scenario.scenario_id,
            "world_pose": list(scenario.viewpoint_world_pose),
            "command_pose": list(scenario.viewpoint_command_pose),
        },
        "geometry": {
            "bunker_radius": 0.63, "brick_radius": 0.12,
            "p450_radius": 0.50, "model_clearance": 0.15,
            "p450_path_bunker_clearance": 1.15,
            "p450_path_brick_clearance": 0.80,
            "p450_manipulation_clearance": 1.80,
            "approach_distance_min": 0.90,
            "approach_distance_max": 2.00,
            "initial_xy_tolerance": 0.15,
            "initial_z_tolerance": 0.12,
        },
        "camera": {
            "info_topic": "/uav1/camera/color/camera_info",
            "optical_frame": "uav1/camera_color_optical_frame",
            "pixel_margin": 40, "min_depth": 0.25, "max_depth": 8.0,
        },
    }


def _viewpoint(scenario):
    return {
        "arrival_tolerance": 0.20, "yaw_tolerance": 0.14,
        "settle_time": 1.5, "waypoint_timeout": 35.0,
        "sample_duration": 6.0,
        "max_settle_linear_speed": 0.10,
        "max_settle_angular_speed": 0.10,
        "takeoff_height": 1.5, "takeoff_tolerance": 0.25,
        "setup_timeout": 30.0, "takeoff_timeout": 30.0,
        "health_timeout": 1.5,
        "viewpoints": [{
            "id": scenario.scenario_id,
            "position": list(scenario.viewpoint_command_pose[:3]),
            "yaw": scenario.viewpoint_command_pose[3],
        }],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrix", required=True)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--output", required=True)
    arguments = parser.parse_args()
    matrix = load_runtime_matrix(arguments.matrix)
    matches = [item for item in matrix.scenarios
               if item.scenario_id == arguments.scenario_id]
    if len(matches) != 1:
        raise SystemExit("scenario id not found exactly once")
    scenario = matches[0]
    output = pathlib.Path(arguments.output)
    output.mkdir(parents=True, exist_ok=True)
    (output / "scenario.yaml").write_text(
        yaml.safe_dump(scenario.as_document(), sort_keys=False),
        encoding="utf-8")
    (output / "aerial-scenario.yaml").write_text(
        yaml.safe_dump(_aerial_scenario(scenario), sort_keys=False),
        encoding="utf-8")
    (output / "viewpoint.yaml").write_text(
        yaml.safe_dump(_viewpoint(scenario), sort_keys=False),
        encoding="utf-8")
    (output / "world.sdf").write_text(_world(scenario) + "\n",
                                       encoding="utf-8")
    (output / "traversal-obstacle.sdf").write_text(
        _traversal_sdf(scenario) + "\n", encoding="utf-8")
    print(json.dumps({
        "scenario_id": scenario.scenario_id,
        "difficulty": scenario.difficulty,
        "scenario_hash": canonical_scenario_hash(scenario),
        "brick_pose": list(scenario.brick_pose),
        "p450_initial": list(scenario.p450_initial),
    }, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
