#!/usr/bin/env python3
import copy
import math
import pathlib
import tempfile
import unittest

import yaml

from paper_benchmark.schema import (
    SchemaError,
    canonical_hash,
    load_baselines,
    load_scenario,
    validate_baselines,
    validate_scenario,
)


PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
FIVE_BASELINE_SCENARIOS = (
    PACKAGE_ROOT / "config/scenarios/clear_nominal_side_up_ground_only.yaml",
    PACKAGE_ROOT / "config/scenarios/clear_nominal_side_up_pose_only_uav.yaml",
    PACKAGE_ROOT / "config/scenarios/clear_nominal_side_up_aerial_bev.yaml",
    PACKAGE_ROOT / "config/scenarios/clear_nominal_side_up_rbp.yaml",
    PACKAGE_ROOT / "config/scenarios/clear_nominal_side_up_task_aware.yaml",
)


def valid_scenario():
    return {
        "schema_version": 1,
        "id": "clear_nominal_side_up",
        "environment": {
            "type": "clear",
            "obstacle_density": "none",
            "task_region": {"center": [1.3, 0.0], "size": [4.0, 4.0]},
            "brick": {
                "frame": "world",
                "pose": [1.3, 0.0, 0.0575, 0.0],
                "orientation_mode": "side_up",
                "dimensions": [0.240, 0.115, 0.053],
            },
            "obstacles": [],
        },
        "perception": {
            "sensor_profile": "p450_d435_mid360",
            "viewpoint_count": 3,
            "viewpoints": [
                {
                    "id": "north_center",
                    "world_pose": [1.3, 1.8, 1.26, -1.3507963267948966],
                    "command_pose": [0.0, 0.0, 1.05, -1.3507963267948966],
                },
                {
                    "id": "north_east",
                    "world_pose": [1.95, 1.7, 1.26, -1.7159977765830698],
                    "command_pose": [0.65, -0.1, 1.05, -1.7159977765830698],
                },
                {
                    "id": "corridor_east",
                    "world_pose": [4.35, 0.0, 1.26, 3.141592653589793],
                    "command_pose": [3.05, -1.8, 1.05, 3.141592653589793],
                },
            ],
        },
        "task": {"method": "task_aware"},
    }


def valid_baselines():
    return {
        "schema_version": 1,
        "methods": {
            "ground_only": {"adapter": "ground_only"},
            "pose_only_uav": {"adapter": "pose_only_uav"},
            "aerial_bev": {"adapter": "aerial_bev_single_candidate"},
            "rbp": {"adapter": "reachability_based_base_placement"},
            "task_aware": {"adapter": "task_aware"},
        },
    }


class SchemaTest(unittest.TestCase):
    def test_five_demo_inputs_share_one_scientific_geometry(self):
        documents = [load_scenario(path).data
                     for path in FIVE_BASELINE_SCENARIOS]
        self.assertEqual(
            [item["task"]["method"] for item in documents],
            ["ground_only", "pose_only_uav", "aerial_bev", "rbp",
             "task_aware"])
        geometry_hashes = set()
        for document in documents:
            geometry = copy.deepcopy(document)
            del geometry["task"]["method"]
            geometry_hashes.add(canonical_hash(geometry))
        self.assertEqual(len(geometry_hashes), 1)

    def test_valid_documents_have_stable_hashes_and_copies(self):
        source = valid_scenario()
        validated = validate_scenario(source)
        reordered = dict(reversed(list(source.items())))
        self.assertEqual(validated.sha256, canonical_hash(reordered))
        source["id"] = "mutated"
        self.assertEqual(validated.data["id"], "clear_nominal_side_up")

    def test_loads_yaml_documents(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            scenario_path = root / "scenario.yaml"
            baseline_path = root / "baseline.yaml"
            scenario_path.write_text(yaml.safe_dump(valid_scenario()))
            baseline_path.write_text(yaml.safe_dump(valid_baselines()))
            self.assertEqual(load_scenario(scenario_path).data["task"]["method"],
                             "task_aware")
            self.assertIn("aerial_bev", load_baselines(baseline_path).data["methods"])

    def test_unknown_and_missing_fields_are_rejected(self):
        payload = valid_scenario()
        payload["unexpected"] = True
        with self.assertRaisesRegex(SchemaError, "unexpected"):
            validate_scenario(payload)
        payload = valid_scenario()
        del payload["environment"]["brick"]["frame"]
        with self.assertRaisesRegex(SchemaError, "frame"):
            validate_scenario(payload)

    def test_non_finite_boolean_and_nonpositive_numbers_are_rejected(self):
        for invalid in (math.nan, math.inf, True):
            payload = valid_scenario()
            payload["environment"]["brick"]["pose"][0] = invalid
            with self.assertRaises(SchemaError):
                validate_scenario(payload)
        payload = valid_scenario()
        payload["environment"]["task_region"]["size"][0] = 0.0
        with self.assertRaises(SchemaError):
            validate_scenario(payload)

    def test_side_up_dimensions_and_world_frame_are_frozen(self):
        for key, value in (("dimensions", [0.24, 0.053, 0.115]),
                           ("orientation_mode", "flat"),
                           ("frame", "map")):
            payload = valid_scenario()
            payload["environment"]["brick"][key] = value
            with self.assertRaises(SchemaError):
                validate_scenario(payload)

    def test_obstacle_schema_is_strict(self):
        payload = valid_scenario()
        payload["environment"]["obstacles"] = [{
            "id": "wall", "role": "traversal", "geometry": "box",
            "pose": [0.8, 0.0, 0.3, 0.0], "size": [0.2, 1.0, 0.6],
        }]
        validate_scenario(payload)
        payload["environment"]["obstacles"][0]["geometry"] = "cylinder"
        with self.assertRaises(SchemaError):
            validate_scenario(payload)

    def test_viewpoint_count_and_unique_ids_are_required(self):
        payload = valid_scenario()
        payload["perception"]["viewpoint_count"] = 2
        with self.assertRaisesRegex(SchemaError, "viewpoint_count"):
            validate_scenario(payload)
        payload = valid_scenario()
        payload["perception"]["viewpoints"][1] = copy.deepcopy(
            payload["perception"]["viewpoints"][0])
        with self.assertRaisesRegex(SchemaError, "unique"):
            validate_scenario(payload)

    def test_only_five_exact_baseline_definitions_are_accepted(self):
        validated = validate_baselines(valid_baselines())
        self.assertEqual(set(validated.data["methods"]), {
            "ground_only", "pose_only_uav", "aerial_bev", "rbp",
            "task_aware"})
        payload = valid_baselines()
        payload["methods"]["task_aware"]["command"] = "unsafe"
        with self.assertRaisesRegex(SchemaError, "command"):
            validate_baselines(payload)
        payload = valid_baselines()
        payload["methods"]["aerial_bev"]["adapter"] = "task_aware"
        with self.assertRaises(SchemaError):
            validate_baselines(payload)


if __name__ == "__main__":
    unittest.main()
