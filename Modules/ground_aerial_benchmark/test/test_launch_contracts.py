import pathlib
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
GROUND = pathlib.Path("/home/lu/navCarProject_ws/bunker_aubo_ws")


class GroundDiscoveryLaunchContractTest(unittest.TestCase):
    def setUp(self):
        self.path = PACKAGE / "launch" / "ground_discovery_phase.launch"
        self.root = ET.parse(str(self.path)).getroot()
        self.text = self.path.read_text()

    def test_phase_uses_existing_gazebo_and_real_trajectory_stack(self):
        self.assertNotIn("empty_world.launch", self.text)
        self.assertNotIn("spawn_initial_discovery_brick", self.text)
        self.assertIn("noetic_stationary_search_urdf.py", self.text)
        self.assertIn("camera_enable_rgbd:=true", self.text)
        self.assertIn("mobile_base:=false", self.text)
        self.assertIn("controller_spawner", self.text)
        self.assertIn("arm_controller", self.text)
        self.assertIn("move_group.launch", self.text)
        self.assertIn("initial_discovery_node.py", self.text)
        self.assertIn("/m3/raw_ground_coarse", self.text)

    def test_all_nine_frozen_views_are_loaded_without_threshold_override(self):
        views = yaml.safe_load((
            GROUND / "src/bunker_aubo_project/brick_initial_discovery/config/"
            "search_views.yaml").read_text())
        self.assertEqual(9, len(views["views"]))
        self.assertIn("brick_initial_discovery)/config/search_views.yaml",
                      self.text)
        for key in ("min_points", "max_xy_spread", "max_z_spread",
                    "max_yaw_spread", "view_timeout"):
            self.assertNotIn('<param name="{}"'.format(key), self.text)

    def test_launch_is_well_formed_and_contains_no_direct_joint_service(self):
        self.assertEqual("launch", self.root.tag)
        self.assertNotIn("set_model_configuration", self.text)
        self.assertNotIn("set_model_state", self.text)

    def test_one_shot_spawn_and_controller_loader_do_not_terminate_phase(self):
        nodes = {node.attrib.get("name"): node
                 for node in self.root.findall("node")}
        self.assertNotEqual("true", nodes["spawn_bunker_aubo"].attrib.get(
            "required"))
        self.assertNotEqual("true", nodes["controller_spawner"].attrib.get(
            "required"))


if __name__ == "__main__":
    unittest.main()
