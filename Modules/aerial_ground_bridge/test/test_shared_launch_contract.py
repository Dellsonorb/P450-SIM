#!/usr/bin/env python3

import pathlib
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class SharedLaunchContractTest(unittest.TestCase):
    def read(self, relative):
        return (PACKAGE / relative).read_text()

    def test_top_level_starts_exactly_one_gazebo_and_explicit_calibration(self):
        launch = self.read("launch/m2_step2_shared_world.launch")
        self.assertEqual(1, launch.count("empty_world.launch"))
        self.assertIn("m2_step2_shared.world", launch)
        self.assertIn("calibration_tf_publisher.py", launch)
        self.assertIn("shared_gazebo_world_map_odom.yaml", launch)
        self.assertIn("aerial_ground_bridge.launch", launch)
        self.assertIn("one_shot_relay_node.py", launch)
        self.assertIn("shared_world_preflight_gate.py", launch)

    def test_world_has_one_static_brick_at_safe_three_metre_pose(self):
        world = self.read("worlds/m2_step2_shared.world")
        self.assertIn('<model name="brick">', world)
        self.assertIn("<static>true</static>", world)
        self.assertIn("<pose>3.0 0.0 0.0265 0 0 0</pose>", world)
        self.assertIn("0.20 0.10 0.053", world)

    def test_p450_wrapper_attaches_official_stack_to_existing_gazebo(self):
        launch = self.read("launch/p450_m1_existing_gazebo.launch")
        self.assertIn("sitl_px4_outdoor.launch", launch)
        self.assertIn('name="vehicle" value="p450_D435i"', launch)
        self.assertIn('name="px4_vehicle" value="p450"', launch)
        self.assertIn("uav_control_main_outdoor.launch", launch)
        self.assertIn("aerial_viewpoint_mission.py", launch)
        self.assertIn("aerial_brick_pose_node.py", launch)
        self.assertIn('from="/m1/viewpoint_state"', launch)
        self.assertIn('to="/m2/raw_viewpoint_state"', launch)
        self.assertIn("m2_step2_viewpoint.yaml", launch)
        self.assertNotIn("empty_world.launch", launch)
        self.assertNotIn("tf_base_camera_", launch)

    def test_frozen_ground_wrapper_reuses_authoritative_nodes_and_input_override(self):
        launch = self.read("launch/frozen_ground_navigation_noetic.launch")
        for token in (
            "bunker_aubo.urdf.xacro",
            "noetic_ground_urdf_adapter.py",
            "mobile_base:=true",
            "navigation_laser:=true",
            "spawn_bunker_aubo",
            "heading_gate_node.py",
            "move_base.yaml",
            "costmap_common.yaml",
            "local_planner.yaml",
            "approach_pose_node.py",
            "approach_pose.yaml",
            "/m2/approach_known_brick_pose",
        ):
            self.assertIn(token, launch)
        self.assertNotIn("empty_world.launch", launch)

    def test_shared_launch_excludes_all_downstream_ground_manipulation(self):
        combined = "\n".join(self.read(path) for path in (
            "launch/m2_step2_shared_world.launch",
            "launch/frozen_ground_navigation_noetic.launch",
            "launch/p450_m1_existing_gazebo.launch",
        )).lower()
        for forbidden in (
            "ground_pick_orchestrator",
            "brick_rgbd_perception",
            "brick_visual_pick",
            "brick_pick_demo",
            "brick_initial_discovery",
            "moveit",
            "refine",
        ):
            self.assertNotIn(forbidden, combined)

    def test_viewpoint_and_scenario_are_exactly_consistent(self):
        viewpoint = yaml.safe_load(self.read("config/m2_step2_viewpoint.yaml"))
        scenario = yaml.safe_load(self.read("config/m2_step2_scenario.yaml"))
        self.assertEqual(1, len(viewpoint["viewpoints"]))
        self.assertEqual(scenario["viewpoint"]["id"], viewpoint["viewpoints"][0]["id"])
        self.assertEqual(scenario["viewpoint"]["command_pose"][:3],
                         viewpoint["viewpoints"][0]["position"])
        self.assertEqual(scenario["viewpoint"]["command_pose"][3],
                         viewpoint["viewpoints"][0]["yaw"])
        initial = scenario["p450_initial"]
        world = scenario["viewpoint"]["world_pose"]
        command = scenario["viewpoint"]["command_pose"]
        self.assertEqual([world[0] - initial[0], world[1] - initial[1]],
                         command[:2])

    def test_all_launch_files_are_well_formed(self):
        for path in (
            "launch/m2_step2_shared_world.launch",
            "launch/frozen_ground_navigation_noetic.launch",
            "launch/p450_m1_existing_gazebo.launch",
        ):
            with self.subTest(path=path):
                ET.parse(str(PACKAGE / path))


if __name__ == "__main__":
    unittest.main()
