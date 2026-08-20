#!/usr/bin/env python3

import unittest

from aerial_ground_bridge.step3_orchestration import Step3StateMachine


TIMEOUTS = {
    "WAIT_RUNTIME": 10.0,
    "AERIAL_ACQUIRE": 40.0,
    "NAVIGATING": 90.0,
    "STABLE_STOP": 5.0,
    "REFINING": 50.0,
    "MANIPULATION_HANDOFF": 30.0,
    "PICKING": 60.0,
    "LANDING": 30.0,
}


class Step3OrchestrationTest(unittest.TestCase):
    def machine(self):
        return Step3StateMachine(TIMEOUTS, minimum_lift=0.10, started_at=0.0)

    def advance_to_stop(self, machine):
        self.assertEqual(["START_AERIAL"], machine.runtime_ready(1.0))
        self.assertEqual([], machine.aerial_pose_forwarded(5.0))
        self.assertEqual([], machine.navigation_arrived(20.0))

    def test_happy_path_orders_refine_pick_lift_and_land(self):
        machine = self.machine()
        self.advance_to_stop(machine)
        self.assertEqual(["REFINE_START"], machine.stable_stop(22.0, 22000000000))
        self.assertEqual(
            ["START_MANIPULATION_HANDOFF"],
            machine.refine_pose(24.0, 24000000000))
        self.assertEqual(["PICK_READY"], machine.manipulation_ready(25.0))
        self.assertEqual([], machine.pick_success(35.0))
        self.assertEqual(["LAND"], machine.lift_verified(36.0, 0.12))
        self.assertEqual([], machine.p450_disarmed(42.0))
        self.assertEqual("SUCCESS", machine.state)
        self.assertEqual([
            "WAIT_RUNTIME", "AERIAL_ACQUIRE", "NAVIGATING",
            "STABLE_STOP", "REFINING", "MANIPULATION_HANDOFF",
            "PICKING", "LANDING", "SUCCESS",
        ], machine.history)

    def test_refine_start_is_one_shot_and_pose_must_be_post_stop(self):
        machine = self.machine()
        self.advance_to_stop(machine)
        self.assertEqual(["REFINE_START"], machine.stable_stop(22.0, 22000000000))
        self.assertEqual([], machine.stable_stop(22.1, 22100000000))
        self.assertEqual(1, machine.actions.count("REFINE_START"))
        self.assertEqual([], machine.refine_pose(23.0, 22000000000))
        self.assertEqual("REFINING", machine.state)
        self.assertEqual("REFINE_NOT_NEW", machine.last_rejection)
        self.assertEqual(
            ["START_MANIPULATION_HANDOFF"],
            machine.refine_pose(23.1, 22000000001))
        self.assertEqual("MANIPULATION_HANDOFF", machine.state)
        self.assertEqual(["PICK_READY"], machine.manipulation_ready(23.2))
        self.assertEqual("PICKING", machine.state)

    def test_land_is_forbidden_until_pick_and_minimum_lift(self):
        machine = self.machine()
        self.advance_to_stop(machine)
        machine.stable_stop(22.0, 22000000000)
        machine.refine_pose(24.0, 24000000000)
        machine.manipulation_ready(25.0)
        self.assertEqual([], machine.lift_verified(30.0, 0.20))
        self.assertEqual("PICKING", machine.state)
        self.assertEqual("PICK_NOT_SUCCESSFUL", machine.last_rejection)
        machine.pick_success(31.0)
        self.assertEqual([], machine.lift_verified(32.0, 0.099))
        self.assertEqual("PICKING", machine.state)
        self.assertEqual("LIFT_BELOW_THRESHOLD", machine.last_rejection)
        self.assertNotIn("LAND", machine.actions)

    def test_each_active_state_uses_its_own_deadline(self):
        machine = self.machine()
        self.assertEqual([], machine.tick(9.99))
        self.assertEqual(["FAIL_SAFE"], machine.tick(10.01))
        self.assertEqual("FAILED", machine.state)
        self.assertEqual("WAIT_RUNTIME:TIMEOUT", machine.failure)

        machine = self.machine()
        machine.runtime_ready(1.0)
        self.assertEqual([], machine.tick(40.99))
        self.assertEqual(["FAIL_SAFE"], machine.tick(41.01))
        self.assertEqual("AERIAL_ACQUIRE:TIMEOUT", machine.failure)

    def test_failure_is_terminal_and_blocks_later_actions(self):
        machine = self.machine()
        machine.runtime_ready(1.0)
        self.assertEqual(["FAIL_SAFE"], machine.fail("AERIAL_ACQUIRE", "TF_MISSING", 2.0))
        self.assertEqual([], machine.aerial_pose_forwarded(3.0))
        self.assertEqual([], machine.navigation_arrived(4.0))
        self.assertEqual([], machine.stable_stop(5.0, 5000000000))
        self.assertEqual([], machine.manipulation_ready(5.5))
        self.assertEqual([], machine.lift_verified(6.0, 1.0))
        self.assertEqual(["START_AERIAL", "FAIL_SAFE"], machine.actions)
        self.assertEqual("AERIAL_ACQUIRE:TF_MISSING", machine.failure)

    def test_forwarded_pose_before_runtime_is_latched_and_replayed_once(self):
        machine = self.machine()
        self.assertEqual([], machine.aerial_pose_forwarded(0.5))
        self.assertEqual("WAIT_RUNTIME", machine.state)
        self.assertEqual(
            ["START_AERIAL", "AERIAL_FORWARDED"],
            machine.runtime_ready(1.0),
        )
        self.assertEqual("NAVIGATING", machine.state)
        self.assertEqual(
            ["WAIT_RUNTIME", "AERIAL_ACQUIRE", "NAVIGATING"],
            machine.history,
        )
        self.assertEqual([], machine.aerial_pose_forwarded(1.5))
        self.assertEqual(1, machine.history.count("NAVIGATING"))

    def test_invalid_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            Step3StateMachine({}, minimum_lift=0.10, started_at=0.0)
        with self.assertRaises(ValueError):
            Step3StateMachine(TIMEOUTS, minimum_lift=0.0, started_at=0.0)


if __name__ == "__main__":
    unittest.main()
