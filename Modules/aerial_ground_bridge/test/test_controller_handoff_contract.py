#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class ControllerHandoffContractTest(unittest.TestCase):
    def test_handoff_prepositions_before_refine_then_respawns_after_pose(self):
        source = (PACKAGE / "scripts" / "controller_handoff_node.py").read_text()
        ordered = (
            "STOPPING_CONTROLLERS",
            "PREPOSITION_OBSERVATION",
            "OBSERVATION_READY",
            "DELETE_NAVIGATION_MODEL",
            "SPAWN_FIXED_MODEL",
            "PREPOSITION_MANIPULATION",
            "STARTING_CONTROLLERS",
            "EXECUTE_OBSERVATION_TRAJECTORY",
            "COMMAND_GRIPPER_OPEN",
            "STABILIZE_GRIPPER",
            "MANIPULATION_READY",
        )
        offsets = [source.index(token) for token in ordered]
        self.assertEqual(sorted(offsets), offsets)
        for service in (
                '"/controller_manager/switch_controller"',
                '"/controller_manager/load_controller"',
                '"/controller_manager/list_controllers"'):
            self.assertIn(service, source)
        for service in (
                '"/gazebo/get_model_state"',
                '"/gazebo/spawn_urdf_model"',
                '"/gazebo/set_model_configuration"',
                '"/gazebo/pause_physics"',
                '"/gazebo/unpause_physics"'):
            self.assertIn(service, source)
        self.assertIn("move_to_camera_observation.py", source)
        self.assertIn("m2_manipulation_observation", source)
        self.assertIn("subprocess.TimeoutExpired", source)
        self.assertNotIn("SetPhysicsProperties", source)
        self.assertIn('"/gazebo/delete_model"', source)
        self.assertIn("static_transform_publisher", source)
        self.assertIn("m2_manipulation_controller_spawner", source)
        self.assertIn("GripperStabilityWindow", source)
        self.assertIn("gripper_stability_timeout", source)
        self.assertIn("FollowJointTrajectoryAction", source)
        self.assertIn("FollowJointTrajectoryGoal", source)
        self.assertIn("JointTrajectoryPoint", source)
        self.assertIn("gripper_open_command_failed", source)

    def test_handoff_is_bounded_fail_closed_and_audited(self):
        source = (PACKAGE / "scripts" / "controller_handoff_node.py").read_text()
        self.assertIn('phase == "MANIPULATION_PREPARE"', source)
        self.assertIn('phase == "MANIPULATION_HANDOFF"', source)
        self.assertIn('self._publish("FAILED"', source)
        self.assertIn("time.monotonic()", source)
        self.assertIn('"controller_states"', source)
        self.assertIn('"handoff_started_ros_ns"', source)
        self.assertIn("self._unpause_safely()", source)

    def test_fixed_model_uses_static_description_without_duplicate_rgbd(self):
        launch = (PACKAGE / "launch" /
                  "frozen_ground_complete_noetic.launch").read_text()
        self.assertIn('name="m2_ground_manipulation_description"', launch)
        self.assertIn("camera_enable_rgbd:=false mobile_base:=false", launch)
        self.assertIn("navigation_laser:=false", launch)
        self.assertIn("camera_observation.yaml", launch)
        self.assertIn('<param name="timeout" value="25.0"/>', launch)
        self.assertIn('<param name="gripper_settle_duration" value="0.8"/>',
                      launch)
        self.assertIn('<param name="gripper_position_tolerance" value="0.05"/>',
                      launch)
        self.assertIn('<param name="gripper_velocity_tolerance" value="0.10"/>',
                      launch)
        self.assertIn('<param name="gripper_motion_time" value="2.0"/>',
                      launch)

    def test_gripper_handoff_dependencies_are_declared(self):
        manifest = (PACKAGE / "package.xml").read_text()
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        for dependency in ("actionlib", "control_msgs", "trajectory_msgs"):
            self.assertIn("<depend>{}</depend>".format(dependency), manifest)
            self.assertIn(dependency, cmake)

    def test_launch_has_handoff_and_refine_still_waits_for_orchestrator_epoch(self):
        launch = (PACKAGE / "launch" /
                  "frozen_ground_complete_noetic.launch").read_text()
        self.assertIn('type="controller_handoff_node.py"', launch)
        self.assertEqual(1, launch.count('--state REFINE_START'))
        self.assertNotIn("move_to_camera_observation.py", launch)


if __name__ == "__main__":
    unittest.main()
