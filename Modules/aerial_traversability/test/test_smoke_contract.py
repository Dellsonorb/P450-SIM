#!/usr/bin/env python3
import os
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = PACKAGE_ROOT / "config" / "smoke_scenarios.yaml"
WORLD = PACKAGE_ROOT / "worlds" / "m5_base.world"
LAUNCH = PACKAGE_ROOT / "launch" / "m5_smoke.launch"
MONITOR = PACKAGE_ROOT / "scripts" / "m5_smoke_monitor.py"
RUNNER = PACKAGE_ROOT / "scripts" / "run_m5_smoke.py"
MODEL_FILES = (
    PACKAGE_ROOT / "models" / "side_obstacle" / "model.sdf",
    PACKAGE_ROOT / "models" / "corridor_wall" / "model.sdf",
    PACKAGE_ROOT / "models" / "full_barrier" / "model.sdf",
)


class SmokeContractTest(unittest.TestCase):
    def test_exact_four_scenarios_and_real_geometry(self):
        self.assertTrue(SCENARIOS.is_file())
        data = yaml.safe_load(SCENARIOS.read_text(encoding="utf-8"))
        self.assertEqual(4, data["expected_count"])
        self.assertEqual(
            ["clear", "side_obstacle", "corridor", "fully_blocked"],
            [item["id"] for item in data["scenarios"]],
        )
        for item in data["scenarios"]:
            self.assertIn("expected_models", item)
            self.assertIn("occupied_regions", item["expected"])
            self.assertIn("free_regions", item["expected"])
            self.assertNotIn("injected_grid", item)
        for model in MODEL_FILES:
            self.assertTrue(model.is_file(), "missing {}".format(model))
            root = ET.parse(str(model)).getroot()
            self.assertIsNotNone(root.find(".//collision/geometry/box/size"))

    def test_free_probes_are_outside_the_mid360_near_ground_blind_zone(self):
        data = yaml.safe_load(SCENARIOS.read_text(encoding="utf-8"))
        for item in data["scenarios"]:
            for region in item["expected"]["free_regions"]:
                # The live Prometheus controller settles near 1.41 m world Z;
                # with the calibrated +0.35 rad mount, reliable ground
                # endpoint evidence begins near world x=4.5.
                self.assertGreaterEqual(float(region["bounds"][0]), 4.5)

    def test_side_obstacle_probe_includes_lidar_visible_box_faces(self):
        data = yaml.safe_load(SCENARIOS.read_text(encoding="utf-8"))
        side = next(item for item in data["scenarios"]
                    if item["id"] == "side_obstacle")
        bounds = side["expected"]["occupied_regions"][0]["bounds"]
        self.assertLessEqual(float(bounds[0]), 4.4)
        self.assertLessEqual(float(bounds[2]), 0.6)
        self.assertGreaterEqual(float(bounds[1]), 5.2)
        self.assertGreaterEqual(float(bounds[3]), 1.4)

    def test_base_world_contains_real_ground_and_brick(self):
        self.assertTrue(WORLD.is_file())
        root = ET.parse(str(WORLD)).getroot()
        self.assertIsNotNone(root.find(".//world"))
        text = WORLD.read_text(encoding="utf-8")
        self.assertIn("ground_plane", text)
        self.assertIn('model name="m1_brick"', text)
        self.assertIn("brick_collision", text)

    def test_smoke_launch_spawns_only_real_selected_obstacles(self):
        self.assertTrue(LAUNCH.is_file())
        ET.parse(str(LAUNCH))
        text = LAUNCH.read_text(encoding="utf-8")
        self.assertIn("m5_aerial_traversability.launch", text)
        self.assertIn("spawn_model", text)
        self.assertIn("side_obstacle", text)
        self.assertIn("corridor_wall", text)
        self.assertIn("full_barrier", text)
        self.assertIn("m5_smoke_monitor.py", text)
        self.assertIn('required="true"', text)

    def test_obstacles_are_spawned_in_the_fixed_viewpoint_observable_band(self):
        launch = LAUNCH.read_text(encoding="utf-8")
        self.assertIn("-model m5_side_obstacle -x 4.8", launch)
        self.assertIn("-model m5_corridor_left -x 4.2", launch)
        self.assertIn("-model m5_corridor_right -x 4.2", launch)
        self.assertIn("-model m5_full_barrier -x 4.8", launch)

    def test_full_barrier_does_not_occlude_the_m1_task_center_source(self):
        launch = LAUNCH.read_text(encoding="utf-8")
        config = yaml.safe_load(SCENARIOS.read_text(encoding="utf-8"))
        blocked = next(item for item in config["scenarios"]
                       if item["id"] == "fully_blocked")
        barrier_bounds = blocked["expected"]["occupied_regions"][0]["bounds"]
        self.assertIn("-model m5_full_barrier -x 4.8", launch)
        self.assertGreater(barrier_bounds[0], 4.5)

    def test_monitor_requires_geometry_map_plane_and_sampling_evidence(self):
        self.assertTrue(MONITOR.is_file())
        self.assertTrue(os.access(str(MONITOR), os.X_OK))
        source = MONITOR.read_text(encoding="utf-8")
        for token in (
            "occupied_overlap",
            "free_probe_ratio",
            "unknown_count",
            "plane_inlier_count",
            "cloud_frame",
            "source_stamp",
            "terminal_state",
            "evidence_frame_count",
            "last_evaluation",
            "SAMPLING:m5_fixed_view",
            "/gazebo/get_model_state",
            "/m1_aerial_viewpoint_mission/start",
        ):
            self.assertIn(token, source)

    def test_monitor_pairs_map_and_status_by_measurement_stamp(self):
        source = MONITOR.read_text(encoding="utf-8")
        for token in (
            "_stamp_key",
            "maps_by_stamp",
            "statuses_by_stamp",
            "common_stamps",
            "sampling_status_counts",
        ):
            self.assertIn(token, source)
        self.assertNotIn("self.latest_map = copy.deepcopy(message)", source)

    def test_runner_is_fixed_to_four_and_records_provenance(self):
        self.assertTrue(RUNNER.is_file())
        self.assertTrue(os.access(str(RUNNER), os.X_OK))
        source = RUNNER.read_text(encoding="utf-8")
        self.assertNotIn("--limit", source)
        for token in (
            "EXPECTED_SCENARIOS",
            "git_head",
            "package_source_sha256",
            "px4_package_path",
            "rospack",
            "dirty_paths",
            "launch_command",
            "environment",
            "artifact_sha256",
        ):
            self.assertIn(token, source)


if __name__ == "__main__":
    unittest.main()
