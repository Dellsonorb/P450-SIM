#!/usr/bin/env python3

import pathlib
import re
import unittest
import xml.etree.ElementTree as ET


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
GROUND_WRAPPER = "launch/frozen_ground_complete_noetic.launch"
SHARED = "launch/m2_step3_shared_world.launch"
P450_WRAPPER = "launch/p450_m1_existing_gazebo.launch"


class Step3LaunchContractTest(unittest.TestCase):
    def read(self, relative):
        return (PACKAGE / relative).read_text()

    def test_complete_launches_are_well_formed_and_start_one_gazebo(self):
        for relative in (GROUND_WRAPPER, SHARED, P450_WRAPPER):
            ET.parse(str(PACKAGE / relative))
        combined = self.read(GROUND_WRAPPER) + self.read(SHARED)
        self.assertEqual(1, combined.count("empty_world.launch"))
        self.assertIn('<arg name="use_sim_time" value="true"/>', self.read(SHARED))
        self.assertEqual(1, combined.count('name="spawn_bunker_aubo"'))
        self.assertEqual(1, combined.count('name="spawn_brick"'))

    def test_mobile_ground_uses_navigation_rgbd_moveit_and_frozen_pick(self):
        launch = self.read(GROUND_WRAPPER)
        for token in (
                "bunker_aubo.urdf.xacro",
                "noetic_ground_urdf_adapter.py",
                "--mobile-plugin-filename libm2_bunker_mobile_manipulation_plugin.so",
                "camera_enable_rgbd:=true",
                "mobile_base:=true",
                "navigation_laser:=true",
                "combined_controllers.yaml",
                "joint_state_controller arm_controller gripper_controller",
                "heading_gate_node.py",
                "move_base",
                "approach_pose_node.py",
                "/m2/approach_known_brick_pose",
                '<param name="work_distance" value="0.67"/>',
                '<param name="reach_min" value="0.64"/>',
                "moveit_planning_execution.launch",
                "perception.launch",
                "pose_estimator.launch",
                "brick_pick.launch",
                "brick_pose_gate.py",
        ):
            self.assertIn(token, launch)
        self.assertNotIn("manual_brick_pose_publisher", launch)
        self.assertNotIn("initial_discovery", launch)

    def test_four_millisecond_world_stabilizes_only_small_inertia_damping(self):
        launch = self.read(GROUND_WRAPPER)
        for joint, proportional, derivative in (
                ("wrist_3_joint", "75.0", "0.1"),
                ("left_outer_knuckle_joint", "20.0", "0.01"),
                ("right_outer_knuckle_joint", "8.0", "0.01")):
            prefix = "/gazebo_ros_control/pid_gains/{}/".format(joint)
            self.assertIn(
                'name="{}p" value="{}"'.format(prefix, proportional),
                launch)
            self.assertIn(
                'name="{}d" value="{}"'.format(prefix, derivative),
                launch)
        self.assertNotIn(
            '/gazebo_ros_control/pid_gains/wrist_3_joint/i"', launch)
        for joint in ("left_outer_knuckle_joint",
                      "right_outer_knuckle_joint"):
            self.assertIn(
                'name="/gazebo_ros_control/pid_gains/{}/i" value="0.0"'.format(
                    joint), launch)

    def test_controller_probe_can_reproduce_yaw_and_gain_boundaries(self):
        probe = self.read("launch/m2_step3_controller_probe.launch")
        for token in (
                '<arg name="brick_yaw" default="0.0"/>',
                '<arg name="left_gripper_p" default="20.0"/>',
                '<arg name="right_gripper_p" default="8.0"/>',
                '<arg name="gripper_i" default="0.0"/>',
                '<arg name="gripper_d" default="0.01"/>',
                '<arg name="brick_yaw" value="$(arg brick_yaw)"/>',
                'left_outer_knuckle_joint/p" value="$(arg left_gripper_p)"',
                'right_outer_knuckle_joint/p" value="$(arg right_gripper_p)"',
                'left_outer_knuckle_joint/i" value="$(arg gripper_i)"',
                'right_outer_knuckle_joint/d" value="$(arg gripper_d)"'):
            self.assertIn(token, probe)

    def test_refine_and_observation_wait_for_post_handoff_refine_epoch(self):
        launch = self.read(GROUND_WRAPPER)
        self.assertIn('type="run_ground_node_after_phase.py"', launch)
        self.assertIn("brick_visual_pick)/scripts/brick_pose_gate.py", launch)
        self.assertIn("--state REFINE_START --timeout 150.0", launch)
        self.assertNotIn("move_to_camera_observation.py", launch)

    def test_phase_runner_has_valid_sim_clock_before_ground_node_constructs(self):
        source = self.read("scripts/run_ground_node_after_phase.py")
        self.assertIn("runpy.run_path", source)
        self.assertIn("rospy.Time.now().to_nsec() > 0", source)
        self.assertIn('phase == arguments.state', source)
        self.assertIn('phase == "FAILED"', source)

    def test_shared_world_spawns_dynamic_brick_and_all_three_models(self):
        launch = self.read(SHARED)
        world = self.read("worlds/m2_step3_shared.world")
        self.assertNotIn('<model name="brick">', world)
        self.assertIn("brick.urdf.xacro", launch)
        self.assertIn('name="spawn_brick"', launch)
        self.assertIn('name="brick_x" default="3.0"', launch)
        self.assertIn("frozen_ground_complete_noetic.launch", launch)
        self.assertIn("p450_m1_existing_gazebo.launch", launch)
        self.assertIn("m2_step3_orchestrator.py", launch)
        self.assertIn("calibration_tf_publisher.py", launch)
        self.assertIn("aerial_ground_bridge.launch", launch)
        self.assertIn("one_shot_relay_node.py", launch)
        self.assertIn("shared_world_preflight_gate.py", launch)

    def test_m1_is_frozen_but_sampling_window_is_owned_by_m2(self):
        p450 = self.read(P450_WRAPPER)
        shared = self.read(SHARED)
        self.assertIn('name="viewpoint_file"', p450)
        self.assertIn('name="sample_duration"', p450)
        self.assertIn('value="$(arg sample_duration)"', p450)
        self.assertIn('name="sample_duration" value="480.0"', shared)
        self.assertIn('name="autostart" value="false"', p450)

    def test_no_coarse_pose_can_feed_frozen_pick_directly(self):
        combined = self.read(GROUND_WRAPPER) + self.read(SHARED)
        self.assertIn(
            '<param name="input_topic" value="/m2/approach_known_brick_pose"/>',
            self.read(GROUND_WRAPPER),
        )
        self.assertEqual(
            1, combined.count('type="run_ground_node_after_phase.py"'))
        self.assertEqual(
            1, combined.count(
                "brick_visual_pick)/scripts/brick_pose_gate.py"))
        self.assertIn('value="/m2/refined_brick_pose"', combined)
        self.assertNotIn("manual_brick_pose_publisher", combined)
        self.assertNotIn('from="/ground_pick/known_brick_pose" to="/brick_pose"',
                         combined)


if __name__ == "__main__":
    unittest.main()
