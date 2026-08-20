#!/usr/bin/env python3

import pathlib
import unittest

import yaml


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "scripts" / "m2_step3_orchestrator.py"


class Step3OrchestratorContractTest(unittest.TestCase):
    def source(self):
        return SOURCE.read_text()

    def test_orchestrator_observes_every_frozen_stage_and_exact_source_key(self):
        source = self.source()
        for token in (
                "Step3StateMachine",
                "StopWindow",
                "ManipulationProgress",
                "measurement_key",
                "parse_quality",
                "parse_bridge_publication",
                "step3_acceptance_passed",
                '"/m1_aerial_brick_pose/brick_pose"',
                '"/m1_aerial_brick_pose/quality_status"',
                '"/ground_pick/known_brick_pose"',
                '"/ground_pick/aerial_bridge/status"',
                '"/m2/one_shot_relay/status"',
                '"/bunker/approach_status"',
                '"/bunker/approach_pose"',
                '"/cmd_vel"',
                '"/odom"',
                '"/visual_pick/status"',
                '"/m2/refined_brick_pose"',
                '"/brick_pose"',
                '"/rosout_agg"',
                '"/uav{}/prometheus/state"',
        ):
            self.assertIn(token, source)
        for result_field in (
                '"aerial_rgb_frames"', '"aerial_depth_frames"',
                '"ground_rgb_frames"', '"ground_depth_frames"',
                '"navigation_terminal_joints"',
                '"navigation_joint_max_abs"',
                '"p450_ground_clearance_xy"'):
            self.assertIn(result_field, source)
        self.assertIn('"P450_GROUND_CLEARANCE"', source)

    def test_measurement_tf_uses_original_stamp_not_latest(self):
        source = self.source()
        self.assertIn("m1.header.stamp", source)
        self.assertIn('lookup_transform(\n            "odom", "world", m1.header.stamp',
                      source)
        self.assertNotIn('lookup_transform("odom", "world", rospy.Time(0)',
                         source)

    def test_refine_phase_is_latched_only_after_fresh_stable_stop(self):
        source = self.source()
        self.assertIn("StopWindow(", source)
        self.assertIn("command_fresh", source)
        self.assertIn("odom_fresh", source)
        self.assertIn("self.machine.stable_stop(", source)
        self.assertIn("rospy.Time.now().to_nsec()", source)
        self.assertIn(
            'rospy.Publisher("/m2/step3/phase", String, queue_size=10, latch=True)',
            source,
        )
        self.assertIn('"REFINE_START"', source)
        self.assertIn("self.machine.refine_pose(", source)

    def test_refine_waits_for_audited_controller_handoff(self):
        source = self.source()
        self.assertIn('"/m2/controller_handoff/status"', source)
        self.assertIn('self._publish_phase("MANIPULATION_PREPARE")', source)
        self.assertIn('state == "OBSERVATION_READY"', source)
        self.assertIn('state == "MANIPULATION_READY"', source)
        self.assertIn("CONTROLLER_HANDOFF_FAILED", source)
        self.assertIn("self.controller_handoff_started and", source)
        self.assertIn('self.machine.state == "STABLE_STOP"', source)

    def test_navigation_joint_drift_stops_at_handoff_boundary(self):
        source = self.source()
        self.assertIn("and not self.controller_handoff_started", source)

    def test_fail_safe_cancels_all_motion_and_repeats_zero_and_land(self):
        source = self.source()
        for topic in (
                '"/move_base/cancel"',
                '"/move_group/cancel"',
                '"/arm_controller/follow_joint_trajectory/cancel"',
                '"/gripper_controller/follow_joint_trajectory/cancel"',
        ):
            self.assertIn(topic, source)
        self.assertIn('rospy.Publisher("/cmd_vel", Twist', source)
        self.assertIn('ServiceProxy(\n            "/m1_aerial_viewpoint_mission/abort", Trigger)',
                      source)
        self.assertIn("UAVCommand.Land", source)
        self.assertIn("self._publish_land()", source)
        self.assertIn("self._publish_zero()", source)

    def test_coarse_and_refine_interfaces_remain_strictly_separate(self):
        source = self.source()
        self.assertNotIn(
            'rospy.Publisher("/ground_pick/known_brick_pose"', source)
        self.assertIn("self.formal_pose_pub = rospy.Publisher(", source)
        launch = (PACKAGE / "launch" / "frozen_ground_complete_noetic.launch").read_text()
        self.assertIn('value="/m2/approach_known_brick_pose"', launch)
        self.assertEqual(
            1, launch.count('type="run_ground_node_after_phase.py"'))
        self.assertEqual(
            1, launch.count(
                "brick_visual_pick)/scripts/brick_pose_gate.py"))

    def test_each_stage_timeout_is_explicit_and_positive(self):
        config = yaml.safe_load(
            (PACKAGE / "config" / "m2_step3_timeouts.yaml").read_text())
        self.assertEqual({
            "WAIT_RUNTIME", "AERIAL_ACQUIRE", "NAVIGATING", "STABLE_STOP",
            "REFINING", "MANIPULATION_HANDOFF", "PICKING", "LANDING",
        }, set(config["stage_timeouts"]))
        self.assertTrue(all(float(value) > 0.0
                            for value in config["stage_timeouts"].values()))
        self.assertGreater(float(config["m1_sampling_duration"]),
                           sum(float(value)
                               for value in config["stage_timeouts"].values()))

    def test_script_install_and_direct_message_dependencies_are_declared(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        manifest = (PACKAGE / "package.xml").read_text()
        self.assertIn("scripts/m2_step3_orchestrator.py", cmake)
        self.assertIn("scripts/wait_for_m2_phase_then_exec.py", cmake)
        self.assertIn("<depend>actionlib_msgs</depend>", manifest)
        self.assertIn("<exec_depend>prometheus_msgs</exec_depend>", manifest)


if __name__ == "__main__":
    unittest.main()
