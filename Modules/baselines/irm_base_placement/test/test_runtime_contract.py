#!/usr/bin/env python3
import json
import math
import pathlib
import re
import unittest

import yaml
import xml.etree.ElementTree as ET


ROOT = pathlib.Path(__file__).resolve().parents[1]
REPO = ROOT.parents[2]


class RuntimeContractTest(unittest.TestCase):
    def test_public_runtime_identity_is_rbp_not_classical_irm(self):
        source = (ROOT / "scripts/rbp_base_placement_node.py").read_text()
        readme = (ROOT / "README.md").read_text()
        self.assertIn('"baseline": "rbp"', source)
        self.assertIn("Reachability-Based Base Placement (RBP)", readme)
        self.assertNotIn("classical IRM", readme)

    def test_launch_replaces_only_approach_and_has_no_m4_m5(self):
        launch = (ROOT / "launch/rbp_ground_downstream.launch").read_text()
        ET.fromstring(launch)
        self.assertIn("baseline_ground_downstream.launch", launch)
        self.assertIn("rbp_base_placement_node.py", launch)
        self.assertNotIn("task_aware_approach", launch)
        self.assertNotIn("aerial_traversability", launch)
        self.assertNotIn("observability", launch.lower())

    def test_runtime_node_uses_ground_safety_not_m4_scoring(self):
        source = (ROOT / "scripts/rbp_base_placement_node.py").read_text()
        for forbidden in ("task_aware_approach", "aerial_traversability",
                          "ScoringWeights", "ObservabilityMetrics"):
            self.assertNotIn(forbidden, source)
        for required in ("candidate_is_clear", "path_sweep_avoids_target",
                         "/move_base/make_plan", "CostmapGrid"):
            self.assertIn(required, source)

    def test_selected_candidate_is_revalidated_before_publication(self):
        source = (ROOT / "scripts/rbp_base_placement_node.py").read_text()
        self.assertRegex(source, re.compile(r"_evaluate\(\s+\(selected,"))
        self.assertIn("CANDIDATE_INVALIDATED_ON_REVALIDATION", source)
        revalidation = source.index("revalidated, revalidation_audit")
        publication = source.index("self.output.publish(approach)")
        self.assertLess(revalidation, publication)

    def test_real_map_names_actual_aubo_chain(self):
        text = (ROOT / "config/aubo_i5_side_up_rbp.json").read_text()
        self.assertIn('"model": "AUBO i5"', text)
        self.assertIn('"base_frame": "aubo_i5_base_link"', text)
        self.assertIn('"tip_frame": "gripper_tcp_link"', text)

    def test_runtime_threshold_keeps_multiple_collision_checked_candidates(self):
        document = json.loads(
            (ROOT / "config/aubo_i5_side_up_rbp.json").read_text())
        configuration = yaml.safe_load(
            (ROOT / "config/rbp_base_placement.yaml").read_text())
        threshold = float(configuration["minimum_reachability"])
        candidates = [item for item in document["samples"]
                      if float(item["reachability"]) >= threshold]
        self.assertGreaterEqual(len(candidates), 5)

    def test_checked_map_covers_front_facing_and_multiple_base_angles(self):
        document = json.loads(
            (ROOT / "config/aubo_i5_side_up_rbp.json").read_text())
        configuration = yaml.safe_load(
            (ROOT / "config/rbp_base_placement.yaml").read_text())
        threshold = float(configuration["minimum_reachability"])
        yaws = [float(item["relative_tool_yaw"])
                for item in document["samples"]
                if float(item["reachability"]) >= threshold]
        self.assertTrue(any(abs(yaw) <= math.radians(15.0) for yaw in yaws))
        self.assertGreaterEqual(
            len({round(math.degrees(yaw)) for yaw in yaws}), 4)

    def test_generator_separates_deterministic_ik_from_collision_check(self):
        source = (ROOT / "scripts/generate_reachability_map.py").read_text()
        server = (ROOT / "src/deterministic_ik_service.cpp").read_text()
        launch = (ROOT / "launch/generate_reachability_map.launch").read_text()
        self.assertIn("GetStateValidity", source)
        self.assertIn("request.ik_request.avoid_collisions = False", source)
        self.assertIn("request.ik_request.timeout = rospy.Duration(0.0)", source)
        self.assertIn("validity_request.robot_state = response.solution", source)
        self.assertIn("validity = state_validity(validity_request)", source)
        self.assertIn("/rbp/deterministic_compute_ik", source)
        self.assertIn("getPositionIK", server)
        self.assertNotIn("searchPositionIK", server)
        self.assertIn("deterministic_ik_service", launch)

    def test_obstacle_smoke_geometry_intersects_navigation_laser_plane(self):
        matrix = yaml.safe_load(
            (ROOT / "config/rbp_smoke_scenarios.yaml").read_text())
        scenario = next(
            item for item in matrix["scenarios"]
            if item["id"] == "rbp_side_obstacle_side_up")
        obstacle = scenario["obstacles"][0]
        laser_height = float(scenario["bunker_pose"][2]) + 0.25
        obstacle_bottom = obstacle["pose"][2] - obstacle["size"][2] * 0.5
        obstacle_top = obstacle["pose"][2] + obstacle["size"][2] * 0.5
        self.assertLessEqual(obstacle_bottom, laser_height)
        self.assertGreaterEqual(obstacle_top, laser_height + 0.02)

    def test_obstacle_smoke_blocks_direct_but_leaves_lateral_rbp_path(self):
        matrix = yaml.safe_load(
            (ROOT / "config/rbp_smoke_scenarios.yaml").read_text())
        scenario = next(
            item for item in matrix["scenarios"]
            if item["id"] == "rbp_side_obstacle_side_up")
        obstacle = scenario["obstacles"][0]
        obstacle_x, obstacle_y = obstacle["pose"][:2]
        obstacle_half_x = obstacle["size"][0] * 0.5
        obstacle_half_y = obstacle["size"][1] * 0.5

        # The navigation laser is rear-mounted at x=-0.30 m.  A tiny object
        # exactly on the robot centreline is hidden by the stowed AUBO and
        # removed by the frozen self-filter.  The staged obstacle must retain
        # a directly observed side bearing while still intersecting the
        # frontal padded footprint below.
        laser_bearing = abs(math.atan2(obstacle_y, obstacle_x + 0.30))
        self.assertGreater(laser_bearing, math.radians(10.0))

        # The direct r670_yp000 placement is 0.82 m behind the brick after
        # accounting for the 0.15 m arm mount.  The real padded footprint is
        # 1.04 x 0.78 m.
        brick_x, brick_y = scenario["brick_pose"][:2]
        direct_x, direct_y = brick_x - 0.82, brick_y
        self.assertLessEqual(
            abs(obstacle_x - direct_x), 0.52 + obstacle_half_x)
        self.assertLessEqual(
            abs(obstacle_y - direct_y), 0.39 + obstacle_half_y)

        # r720_ym060 is an existing map sample (not a new candidate).  Its
        # straight-line bearing is below the frozen 30-degree DWA gate.  At
        # the obstacle x, the path must clear the yaw-projected padded
        # footprint; its endpoint must also clear the circumscribed footprint.
        lateral_yaw = math.radians(60.0)
        arm_radius = 0.15 + 0.72
        lateral_x = brick_x - math.cos(lateral_yaw) * arm_radius
        lateral_y = brick_y - math.sin(lateral_yaw) * arm_radius
        path_y = lateral_y * obstacle_x / lateral_x
        path_yaw = math.atan2(lateral_y, lateral_x)
        projected_half_y = (0.39 * abs(math.cos(path_yaw)) +
                            0.52 * abs(math.sin(path_yaw)))
        self.assertGreater(
            abs(path_y - obstacle_y),
            projected_half_y + obstacle_half_y + 0.02)
        endpoint_clearance = math.hypot(
            lateral_x - obstacle_x, lateral_y - obstacle_y)
        self.assertGreater(
            endpoint_clearance,
            math.hypot(0.52, 0.39) +
            math.hypot(obstacle_half_x, obstacle_half_y) + 0.02)


if __name__ == "__main__":
    unittest.main()
