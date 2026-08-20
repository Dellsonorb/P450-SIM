import unittest
import xml.etree.ElementTree as ET

from ground_aerial_benchmark.runtime_quiescence import (
    SEARCH_RUNTIME_NODES,
    SEARCH_RUNTIME_SERVICES,
    disable_controlled_subtree_gravity,
    namespace_search_camera_plugins,
    remaining_search_runtime,
)


class RuntimeQuiescenceTest(unittest.TestCase):
    def test_stationary_search_disables_gravity_only_below_controlled_joint(self):
        root = ET.fromstring("""
          <robot>
            <link name="base"/><link name="shoulder"/><link name="camera"/>
            <joint name="arm_joint"><parent link="base"/>
              <child link="shoulder"/></joint>
            <joint name="camera_joint"><parent link="shoulder"/>
              <child link="camera"/></joint>
          </robot>""")
        disabled = disable_controlled_subtree_gravity(root, ("arm_joint",))
        self.assertEqual(("camera", "shoulder"), disabled)
        settings = {item.get("reference"): item.findtext("gravity")
                    for item in root.findall("gazebo")}
        self.assertEqual({"camera": "false", "shoulder": "false"}, settings)
        self.assertNotIn("base", settings)

    def test_accepts_only_when_model_nodes_and_services_are_all_absent(self):
        self.assertEqual([], remaining_search_runtime(False, [], []))

    def test_reports_every_kind_of_stale_registration(self):
        remaining = remaining_search_runtime(
            True,
            [SEARCH_RUNTIME_NODES[0], "/unrelated"],
            [SEARCH_RUNTIME_SERVICES[0], "/unrelated/service"])
        self.assertIn("model:bunker_aubo", remaining)
        self.assertIn("node:" + SEARCH_RUNTIME_NODES[0], remaining)
        self.assertIn("service:" + SEARCH_RUNTIME_SERVICES[0], remaining)
        self.assertNotIn("node:/unrelated", remaining)
        self.assertNotIn("service:/unrelated/service", remaining)

    def test_tracks_plugins_that_collide_during_search_to_navigation_handoff(self):
        for registration in (
                "/move_group", "/robot_state_publisher",
                "/controller_manager/load_controller",
                "/d435_color/set_parameters",
                "/d435_depth/set_parameters"):
            self.assertIn(
                registration, SEARCH_RUNTIME_NODES + SEARCH_RUNTIME_SERVICES)

    def test_search_camera_services_are_namespaced_without_changing_topics(self):
        root = ET.fromstring("""
          <robot><gazebo>
            <plugin name="d435_color_controller">
              <cameraName>d435_color</cameraName>
              <imageTopicName>/camera/color/image_raw</imageTopicName>
            </plugin>
            <plugin name="d435_depth_controller">
              <cameraName>d435_depth</cameraName>
              <depthImageTopicName>/camera/depth/image_rect_raw</depthImageTopicName>
            </plugin>
          </gazebo></robot>""")
        namespace_search_camera_plugins(root)
        plugins = {item.get("name"): item for item in root.iter("plugin")}
        self.assertEqual(
            "m3_search_d435_color",
            plugins["d435_color_controller"].findtext("cameraName"))
        self.assertEqual(
            "m3_search_d435_depth",
            plugins["d435_depth_controller"].findtext("cameraName"))
        self.assertEqual(
            "/camera/color/image_raw",
            plugins["d435_color_controller"].findtext("imageTopicName"))
        self.assertEqual(
            "/camera/depth/image_rect_raw",
            plugins["d435_depth_controller"].findtext("depthImageTopicName"))

    def test_search_camera_namespacing_fails_closed_on_incomplete_urdf(self):
        root = ET.fromstring(
            '<robot><plugin name="d435_color_controller"/></robot>')
        with self.assertRaises(ValueError):
            namespace_search_camera_plugins(root)


if __name__ == "__main__":
    unittest.main()
