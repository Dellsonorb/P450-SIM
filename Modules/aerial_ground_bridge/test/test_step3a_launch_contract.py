#!/usr/bin/env python3

import pathlib
import re
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
WRAPPER = "launch/frozen_ground_manipulation_noetic.launch"
SMOKE = "launch/m2_step3a_static_smoke.launch"


class Step3ALaunchContractTest(unittest.TestCase):
    def read(self, relative):
        return (PACKAGE / relative).read_text()

    def test_launches_are_well_formed_and_start_exactly_one_gazebo(self):
        for relative in (WRAPPER, SMOKE):
            ET.parse(str(PACKAGE / relative))
        combined = self.read(WRAPPER) + self.read(SMOKE)
        self.assertEqual(1, combined.count("empty_world.launch"))

    def test_wrapper_reuses_the_frozen_refine_and_pick_chain(self):
        combined = self.read(WRAPPER) + self.read(SMOKE)
        for token in (
                "noetic_ground_urdf_adapter.py",
                "bunker_aubo.urdf.xacro",
                "camera_enable_rgbd:=true",
                "mobile_base:=false",
                "navigation_laser:=false",
                "combined_controllers.yaml",
                "joint_state_controller arm_controller gripper_controller",
                "moveit_planning_execution.launch",
                "perception.launch",
                "pose_estimator.launch",
                "brick_pick.launch",
                "wait_for_controller_then_exec.py",
                "move_to_camera_observation.py",
                "brick_pose_gate.py",
                "m2_step3a_smoke_monitor.py",
        ):
            self.assertIn(token, combined)
        self.assertNotIn("manual_brick_pose_publisher", combined)

    def test_observation_exec_waits_for_running_arm_controller(self):
        wrapper = self.read(WRAPPER)
        self.assertIn(
            "wait_for_controller_then_exec.py --controller arm_controller "
            "--timeout 30.0 --", wrapper)

    def test_static_scenario_is_the_frozen_center_grasp_geometry(self):
        wrapper = self.read(WRAPPER)
        self.assertIn('name="brick_x" default="0.82"', wrapper)
        self.assertIn('name="brick_y" default="0.0"', wrapper)
        self.assertIn('name="brick_z" default="0.0265"', wrapper)
        self.assertIn('name="brick_yaw" default="0.0"', wrapper)
        self.assertIn('name="mobile_base" value="false"', wrapper)
        self.assertIn('name="navigation_laser" value="false"', wrapper)

    def test_noetic_wrapper_adds_only_bounded_execution_monitor_slack(self):
        wrapper = self.read(WRAPPER)
        match = re.search(
            r'name="/move_group/trajectory_execution/'
            r'allowed_goal_duration_margin"\s+value="([0-9.]+)"',
            wrapper)
        self.assertIsNotNone(match)
        controllers = yaml.safe_load(pathlib.Path(
            "/home/lu/navCarProject_ws/bunker_aubo_ws/src/"
            "bunker_aubo_project/bunker_aubo_gazebo/config/"
            "combined_controllers.yaml").read_text())
        self.assertEqual(
            float(controllers["arm_controller"]["constraints"]["goal_time"]),
            float(match.group(1)))
        self.assertNotIn("allowed_execution_duration_scaling", wrapper)

    def test_gazebo11_overlay_retunes_only_arm_proportional_and_derivative_gains(self):
        wrapper = self.read(WRAPPER)
        gains = {
            (joint, term): value
            for joint, term, value in re.findall(
            r'name="/gazebo_ros_control/pid_gains/'
            r'([^"/]+)/([pd])"\s+value="([0-9.]+)"',
            wrapper)
        }
        self.assertEqual({
            ("shoulder_pan_joint", "p"): "1250.0",
            ("shoulder_pan_joint", "d"): "100.0",
            ("shoulder_lift_joint", "p"): "3000.0",
            ("shoulder_lift_joint", "d"): "100.0",
            ("elbow_joint", "p"): "750.0",
            ("elbow_joint", "d"): "10.0",
            ("wrist_1_joint", "p"): "250.0",
            ("wrist_1_joint", "d"): "10.0",
            ("wrist_2_joint", "p"): "125.0",
            ("wrist_2_joint", "d"): "5.0",
            ("wrist_3_joint", "p"): "75.0",
            ("wrist_3_joint", "d"): "2.0",
        }, gains)
        self.assertNotRegex(
            wrapper,
            r'/gazebo_ros_control/pid_gains/[^"/]+/(?:i|i_clamp)"')
        self.assertNotIn("stopped_velocity_tolerance", wrapper)

    def test_out_of_scope_subsystems_are_absent(self):
        combined = (self.read(WRAPPER) + self.read(SMOKE)).lower()
        for forbidden in (
                "sitl_px4",
                "prometheus",
                "aerial_ground_bridge.launch",
                "one_shot_relay",
                "approach_pose_node.py",
                "move_base",
                "ground_pick_node.py",
                "initial_discovery_node.py",
                "bunker_navigation",
        ):
            self.assertNotIn(forbidden, combined)


if __name__ == "__main__":
    unittest.main()
