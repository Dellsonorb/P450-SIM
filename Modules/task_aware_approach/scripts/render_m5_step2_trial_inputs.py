#!/usr/bin/env python3
"""Render one immutable M5 Step 2 scene into the frozen M3 runtime schema."""

import argparse
import json
import math
import pathlib
import sys
import xml.etree.ElementTree as ET

import yaml


MODULES = pathlib.Path(__file__).resolve().parents[2]
GROUND_SCRIPTS = MODULES / "ground_aerial_benchmark" / "scripts"
if str(GROUND_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(GROUND_SCRIPTS))

import render_m3_trial_inputs as shared_renderer  # noqa: E402
from ground_aerial_benchmark.paper_scenarios import (  # noqa: E402
    canonical_paper_scenario_hash,
    load_paper_scenario,
)


def _corridor_sdf(scenario):
    obstacle = scenario.obstacles[0]
    sdf = ET.Element("sdf", version="1.6")
    model = ET.SubElement(sdf, "model", name=obstacle.model)
    ET.SubElement(model, "static").text = "true"
    for name, offset_y in (("left", 0.72), ("right", -0.72)):
        link = ET.SubElement(model, "link", name=name)
        ET.SubElement(link, "pose").text = "0 {} 0 0 0 0".format(offset_y)
        for kind in ("collision", "visual"):
            item = ET.SubElement(link, kind, name=kind)
            geometry = ET.SubElement(item, "geometry")
            box = ET.SubElement(geometry, "box")
            ET.SubElement(box, "size").text = "1.20 0.18 0.60"
            if kind == "visual":
                material = ET.SubElement(item, "material")
                ET.SubElement(material, "ambient").text = "0.85 0.55 0.08 1"
                ET.SubElement(material, "diffuse").text = "0.85 0.55 0.08 1"
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True)


def _fully_blocked_sdf(scenario):
    """Render the audited wall plus one real low northern buttress.

    The continuous transverse wall is already physically blocking.  The
    buttress stays below the Ground scan plane and gives the sparse simulated
    Mid360 a non-grazing surface on the otherwise under-observed north half.
    It is collision geometry, not perception metadata.
    """
    obstacle = scenario.obstacles[0]
    sdf = ET.Element("sdf", version="1.6")
    model = ET.SubElement(sdf, "model", name=obstacle.model)
    ET.SubElement(model, "static").text = "true"
    boxes = (
        ("transverse_wall", (0.0, 0.0, 0.0), obstacle.size),
        ("positive_side_buttress", (0.43, 0.50, 0.0),
         (1.20, 0.60, 0.60)),
    )
    for name, pose, size in boxes:
        link = ET.SubElement(model, "link", name=name)
        ET.SubElement(link, "pose").text = \
            "{} {} {} 0 0 0".format(*pose)
        for kind in ("collision", "visual"):
            item = ET.SubElement(link, kind, name=kind)
            geometry = ET.SubElement(item, "geometry")
            box = ET.SubElement(geometry, "box")
            ET.SubElement(box, "size").text = "{} {} {}".format(*size)
            if kind == "visual":
                material = ET.SubElement(item, "material")
                ET.SubElement(material, "ambient").text = "0.70 0.10 0.65 1"
                ET.SubElement(material, "diffuse").text = "0.70 0.10 0.65 1"
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True)


def _world(scenario):
    root = ET.fromstring(shared_renderer._world(scenario))
    world = root.find("world")
    plugin = ET.SubElement(
        world, "plugin", name="m5_aerial_sensor_quiescer",
        filename="libm5_aerial_sensor_quiescer.so")
    ET.SubElement(plugin, "model_name").text = "p450_D435i_mid360_0"
    ET.SubElement(plugin, "service_name").text = \
        "/m5/quiesce_aerial_sensors"
    return ET.tostring(root, encoding="unicode", xml_declaration=True)


def _bind_m5_preflight_envelope(aerial, scenario):
    """Bind the startup-consistency check to the immutable M5 geometry.

    The inherited 2 m upper bound was an M2 single-scene audit envelope, not
    a navigation or manipulation safety gate.  Preserve every fixed model pose
    and expand only that envelope enough to include the configured scene plus
    its existing initial-pose tolerances.
    """
    bunker = scenario.bunker_pose
    brick = scenario.brick_pose
    configured_distance = math.hypot(
        float(brick[0]) - float(bunker[0]),
        float(brick[1]) - float(bunker[1]))
    geometry = aerial["geometry"]
    tolerance = float(geometry["initial_xy_tolerance"])
    geometry["approach_distance_max"] = max(
        float(geometry["approach_distance_max"]),
        configured_distance + 2.0 * tolerance)
    return float(geometry["approach_distance_max"])


def render(matrix_path, scenario_id, output):
    document = yaml.safe_load(matrix_path.read_text(encoding="utf-8"))
    matches = [item for item in document.get("scenarios", [])
               if item.get("id") == scenario_id]
    if len(matches) != 1:
        raise ValueError("M5 Step 2 scenario id not found exactly once")
    scenario = load_paper_scenario(matches[0])
    output.mkdir(parents=True, exist_ok=True)

    aerial = shared_renderer._aerial_scenario(scenario)
    aerial["models"]["p450"] = "p450_D435i_mid360_0"
    preflight_approach_max = _bind_m5_preflight_envelope(aerial, scenario)
    if scenario_id == "corridor":
        traversal = _corridor_sdf(scenario)
    elif scenario_id == "fully_blocked":
        traversal = _fully_blocked_sdf(scenario)
    else:
        traversal = shared_renderer._traversal_sdf(scenario)
    files = {
        "scenario.yaml": yaml.safe_dump(
            scenario.as_document(), sort_keys=False),
        "aerial-scenario.yaml": yaml.safe_dump(aerial, sort_keys=False),
        "viewpoint.yaml": yaml.safe_dump(
            shared_renderer._viewpoint(scenario), sort_keys=False),
        "world.sdf": _world(scenario) + "\n",
        "traversal-obstacle.sdf": traversal + "\n",
    }
    for name, contents in files.items():
        (output / name).write_text(contents, encoding="utf-8")
    return {
        "scenario_id": scenario.scenario_id,
        "condition": scenario.condition,
        "scenario_hash": canonical_paper_scenario_hash(scenario),
        "brick_pose": list(scenario.brick_pose),
        "p450_initial": list(scenario.p450_initial),
        "p450_model": "p450_D435i_mid360_0",
        "m5_preflight_approach_distance_max": preflight_approach_max,
        "corridor_physical_geometry": scenario_id == "corridor",
        "fully_blocked_physical_geometry": (
            "transverse_wall_plus_positive_side_buttress"
            if scenario_id == "fully_blocked" else None),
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
