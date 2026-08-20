import pathlib
import unittest
import xml.etree.ElementTree as ET


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class SharedRuntimeContractTest(unittest.TestCase):
    def test_shared_downstream_is_the_only_approach_navigation_refine_pick_stack(self):
        path = PACKAGE / "launch" / "shared_ground_downstream.launch"
        root = ET.parse(str(path)).getroot()
        text = path.read_text()
        self.assertEqual("launch", root.tag)
        self.assertIn("frozen_ground_complete_noetic.launch", text)
        self.assertIn("ground_pick_orchestrator", text)
        self.assertIn("ground_pick_node.py", text)
        self.assertIn("/m3/coarse_pose", text)
        self.assertIn("/m2/approach_known_brick_pose", text)
        self.assertIn("ground_pick_manipulation_description", text)
        self.assertIn("ground_pick_refine_gate", text)
        self.assertIn("ground_pick_observation", text)

    def test_shared_downstream_does_not_override_frozen_thresholds_or_publish_manual_pose(self):
        text = (PACKAGE / "launch" /
                "shared_ground_downstream.launch").read_text()
        for forbidden in (
                "manual_brick_pose_publisher", "send_approach_pose.py",
                'name="min_points"', 'name="max_xy_spread"',
                'name="lethal_cost_threshold"',
                'name="minimum_sample_span"'):
            self.assertNotIn(forbidden, text)

    def test_aerial_source_reuses_m1_bridge_preflight_and_one_shot(self):
        path = PACKAGE / "launch" / "aerial_source.launch"
        root = ET.parse(str(path)).getroot()
        text = path.read_text()
        self.assertEqual("launch", root.tag)
        self.assertIn("p450_m1_existing_gazebo.launch", text)
        self.assertIn("calibration_tf_publisher.py", text)
        self.assertIn("aerial_ground_bridge.launch", text)
        self.assertIn("one_shot_relay_node.py", text)
        self.assertIn("shared_world_preflight_gate.py", text)
        self.assertIn("/m3/raw_aerial_coarse", text)
        self.assertNotIn("manual_brick_pose_publisher", text)
        self.assertNotIn("ground_pick_node.py", text)

    def test_only_strategy_specific_topics_feed_common_gate(self):
        ground = (PACKAGE / "launch" /
                  "ground_discovery_phase.launch").read_text()
        aerial = (PACKAGE / "launch" / "aerial_source.launch").read_text()
        downstream = (PACKAGE / "launch" /
                      "shared_ground_downstream.launch").read_text()
        self.assertIn("/m3/raw_ground_coarse", ground)
        self.assertIn("/m3/raw_aerial_coarse", aerial)
        self.assertNotIn("/m3/coarse_pose", ground)
        self.assertNotIn("/m3/coarse_pose", aerial)
        self.assertIn("/m3/coarse_pose", downstream)

    def test_noetic_wrapper_executes_validated_controller_handoff_before_pick(self):
        launch = (PACKAGE / "launch" /
                  "shared_ground_downstream.launch").read_text()
        relay = (PACKAGE / "scripts" /
                 "controller_stable_pose_relay.py").read_text()
        self.assertIn("/m3/pre_stable_brick_pose", launch)
        self.assertIn("controller_stable_pose_relay.py", launch)
        self.assertIn("/brick_pose", launch)
        self.assertIn("FollowJointTrajectoryAction", relay)
        self.assertIn("self.arm_client", relay)
        self.assertIn("GoalStatus.SUCCEEDED", relay)
        self.assertNotIn("subprocess.Popen", relay)
        self.assertNotIn("move_to_camera_observation.py", relay)
        self.assertIn("GripperStabilityWindow", relay)
        self.assertIn("SwitchController", relay)
        self.assertIn("SetModelConfiguration", relay)
        self.assertIn("PREPOSITION_MANIPULATION", relay)
        self.assertIn("POSTSTART_OBSERVATION_RESET", relay)
        self.assertIn("_wait_arm_action_wall", relay)
        self.assertIn("time.monotonic()", relay)
        self.assertIn("EXECUTE_OBSERVATION_TRAJECTORY", relay)
        self.assertIn("COMMAND_GRIPPER_OPEN", relay)
        self.assertIn("STABILIZE_GRIPPER", relay)
        self.assertIn("MANIPULATION_READY", relay)
        self.assertNotIn("GoalStatus.ABORTED", relay)
        self.assertIn('<param name="timeout" value="45.0"/>', launch)
        self.assertIn('<param name="model_service_timeout" value="20.0"/>',
                      launch)
        self.assertNotIn("minimum_delay", launch)


if __name__ == "__main__":
    unittest.main()
