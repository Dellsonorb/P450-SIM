#!/usr/bin/env python3
import os
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
P450_LAUNCH = PACKAGE_ROOT / "launch" / "p450_m5_existing_gazebo.launch"
DEMO_LAUNCH = PACKAGE_ROOT / "launch" / "m5_aerial_traversability.launch"
TF_NODE = PACKAGE_ROOT / "scripts" / "conditional_lidar_tf_node.py"
RVIZ = PACKAGE_ROOT / "rviz" / "m5_aerial_traversability.rviz"
VIEWPOINT = PACKAGE_ROOT / "config" / "viewpoint.yaml"
LIDAR_EXTRINSIC = PACKAGE_ROOT / "config" / "p450_lidar_extrinsic.yaml"


class LaunchContractTest(unittest.TestCase):
    def test_p450_reuses_combined_sensor_model_without_legacy_tf_parent(self):
        self.assertTrue(P450_LAUNCH.is_file())
        text = P450_LAUNCH.read_text(encoding="utf-8")
        self.assertIn('name="vehicle" value="p450_D435i_mid360"', text)
        self.assertIn('name="px4_vehicle" value="p450"', text)
        self.assertIn("world_tf_bridge.py", text)
        self.assertIn("conditional_lidar_tf_node.py", text)
        self.assertIn("livox_custom_to_pointcloud2_node.py", text)
        self.assertNotIn("sitl_p450_d435i_mid360.launch", text)
        self.assertNotIn("static_transform_publisher", text)

    def test_tf_wrapper_checks_before_publishing_fallback(self):
        self.assertTrue(TF_NODE.is_file())
        source = TF_NODE.read_text(encoding="utf-8")
        self.assertIn("can_transform", source)
        self.assertIn("reuse_wait", source)
        self.assertIn("StaticTransformBroadcaster", source)
        self.assertIn("uav1/base_link_gt", source)
        self.assertIn("uav1/lidar_link", source)
        self.assertIn("source_parent", source)
        self.assertIn("extrinsic_error", source)
        self.assertIn("REUSED", source)
        self.assertIn("FALLBACK_PUBLISHED", source)
        self.assertTrue(os.access(str(TF_NODE), os.X_OK))

    def test_existing_p450_lidar_tf_is_calibrated_before_delayed_fallback(self):
        self.assertTrue(LIDAR_EXTRINSIC.is_file())
        extrinsic = yaml.safe_load(LIDAR_EXTRINSIC.read_text(encoding="utf-8"))
        self.assertEqual(0.13, extrinsic["Lidar"]["offset_x"])
        self.assertEqual(0.23, extrinsic["Lidar"]["offset_z"])
        self.assertEqual(0.35, extrinsic["Lidar"]["offset_pitch"])

        text = P450_LAUNCH.read_text(encoding="utf-8")
        control_include = text.index("uav_control_main_outdoor.launch")
        calibration_load = text.index("p450_lidar_extrinsic.yaml")
        self.assertGreater(calibration_load, control_include)
        self.assertIn('ns="uav_control_main_$(arg uav_id)"', text)
        self.assertIn('<param name="reuse_wait" value="20.0"/>', text)
        self.assertIn('<remap from="/tf" to="/m5/uav_control_tf"/>', text)
        self.assertIn(
            '<param name="source_parent_frame" value="uav$(arg uav_id)/base_link"/>',
            text,
        )
        self.assertIn(
            '<param name="parent_frame" value="uav$(arg uav_id)/base_link_gt"/>',
            text,
        )
        self.assertIn(
            '<rosparam param="sensor_translation">[0.0, 0.0, 0.05]</rosparam>',
            text,
        )
        self.assertIn(
            '<rosparam param="sensor_rpy">[0.0, 0.0, 0.0]</rosparam>',
            text,
        )
        tf_source = TF_NODE.read_text(encoding="utf-8")
        self.assertIn("compose_rigid_transforms", tf_source)
        self.assertIn("sensor_translation", tf_source)

    def test_m5_task_center_feed_is_not_starved_by_the_m1_sampling_lock(self):
        text = P450_LAUNCH.read_text(encoding="utf-8")
        self.assertIn(
            '<param name="require_sampling_state" value="false"/>', text
        )
        self.assertGreater(
            text.index('<param name="require_sampling_state" value="false"/>'),
            text.index("brick_aerial_perception)/config/perception.yaml"),
        )

    def test_demo_uses_sim_time_and_loads_mapper_config(self):
        self.assertTrue(DEMO_LAUNCH.is_file())
        root = ET.parse(str(DEMO_LAUNCH)).getroot()
        text = DEMO_LAUNCH.read_text(encoding="utf-8")
        self.assertIn('name="use_sim_time" value="true"', text)
        self.assertIn("traversability.yaml", text)
        self.assertIn("aerial_traversability_node.py", text)
        self.assertIn("m5_aerial_traversability.rviz", text)
        self.assertNotIn("task_aware_approach", text)
        self.assertNotIn("move_base", text)
        self.assertEqual("launch", root.tag)

    def test_viewpoint_is_one_fixed_settled_sampling_pose(self):
        self.assertTrue(VIEWPOINT.is_file())
        config = yaml.safe_load(VIEWPOINT.read_text(encoding="utf-8"))
        self.assertEqual(1, len(config["viewpoints"]))
        self.assertGreaterEqual(config["settle_time"], 1.5)
        # The combined RGB-D + MID360 Gazebo workload can deliver M1's first
        # stable pose close to the old eight-second boundary.  Preserve a
        # deterministic in-air window for task-centred BEV accumulation.
        self.assertGreaterEqual(config["sample_duration"], 12.0)
        launch_text = P450_LAUNCH.read_text(encoding="utf-8")
        self.assertIn('<arg name="sample_duration" default="15.0"/>', launch_text)

    def test_rviz_displays_map_and_both_classified_clouds(self):
        self.assertTrue(RVIZ.is_file())
        text = RVIZ.read_text(encoding="utf-8")
        self.assertIn("Fixed Frame: world", text)
        for topic in (
            "/m5/aerial_points",
            "/m5/aerial_traversability",
            "/m5/aerial_ground_points",
            "/m5/aerial_obstacle_points",
            "/m5/task_region",
        ):
            self.assertIn(topic, text)
        self.assertIn("Class: rviz/TopDownOrtho", text)
        self.assertIn("Scale: 90", text)


if __name__ == "__main__":
    unittest.main()
