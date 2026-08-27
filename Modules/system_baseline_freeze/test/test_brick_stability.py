#!/usr/bin/env python3

import math
import unittest

from system_baseline_freeze.stability import (
    BrickObservation,
    BrickStabilityConfig,
    BrickStabilityGate,
)


def _config():
    return BrickStabilityConfig(
        expected_x=1.30,
        expected_y=0.0,
        expected_z=0.0575,
        expected_yaw=0.0,
        max_xy_error=0.008,
        max_height_error=0.003,
        max_tilt=math.radians(3.0),
        max_yaw_error=math.radians(4.0),
        max_linear_speed=0.005,
        max_angular_speed=0.03,
        settle_duration=2.0,
        max_update_age=0.25,
    )


def _observation(stamp, **changes):
    values = {
        "stamp": stamp,
        "x": 1.30,
        "y": 0.0,
        "z": 0.0575,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "linear_speed": 0.0,
        "angular_speed": 0.0,
    }
    values.update(changes)
    return BrickObservation(**values)


class BrickStabilityGateTest(unittest.TestCase):
    def test_requires_continuous_stability_window(self):
        gate = BrickStabilityGate(_config())

        self.assertEqual("WAITING", gate.observe(_observation(1.0), 1.0).state)
        self.assertEqual("WAITING", gate.observe(_observation(2.9), 2.9).state)
        ready = gate.observe(_observation(3.01), 3.01)

        self.assertEqual("READY", ready.state)
        self.assertGreaterEqual(ready.audit["stable_duration"], 2.0)

    def test_unstable_sample_resets_preflight_settle_window(self):
        gate = BrickStabilityGate(_config())
        gate.observe(_observation(1.0), 1.0)
        reset = gate.observe(_observation(2.0, linear_speed=0.02), 2.0)
        gate.observe(_observation(2.1), 2.1)

        self.assertEqual("WAITING", reset.state)
        self.assertEqual("LINEAR_SPEED", reset.reason)
        self.assertEqual("WAITING", gate.observe(_observation(4.0), 4.0).state)
        self.assertEqual("READY", gate.observe(_observation(4.11), 4.11).state)

    def test_tip_after_ready_before_t0_latches_terminal_failure(self):
        gate = BrickStabilityGate(_config())
        gate.observe(_observation(1.0), 1.0)
        gate.observe(_observation(3.1), 3.1)

        failed = gate.observe(
            _observation(3.2, roll=math.radians(12.0)), 3.2)
        repeated = gate.observe(_observation(3.3), 3.3)

        self.assertEqual("FAILED", failed.state)
        self.assertEqual("TILT", failed.reason)
        self.assertEqual("FAILED", repeated.state)
        self.assertEqual("TILT", repeated.reason)

    def test_slide_height_yaw_and_twist_are_independent_fail_reasons(self):
        changes = (
            ({"x": 1.32}, "XY_POSITION"),
            ({"z": 0.050}, "CENTER_HEIGHT"),
            ({"yaw": math.radians(8.0)}, "YAW"),
            ({"angular_speed": 0.10}, "ANGULAR_SPEED"),
        )
        for delta, reason in changes:
            gate = BrickStabilityGate(_config())
            gate.observe(_observation(1.0), 1.0)
            gate.observe(_observation(3.1), 3.1)
            result = gate.observe(_observation(3.2, **delta), 3.2)
            self.assertEqual("FAILED", result.state)
            self.assertEqual(reason, result.reason)

    def test_stale_stream_after_ready_fails_closed(self):
        gate = BrickStabilityGate(_config())
        gate.observe(_observation(1.0), 1.0)
        gate.observe(_observation(3.1), 3.1)

        result = gate.poll(3.36)

        self.assertEqual("FAILED", result.state)
        self.assertEqual("MODEL_STATE_STALE", result.reason)

    def test_missing_model_after_ready_fails_closed(self):
        gate = BrickStabilityGate(_config())
        self.assertEqual("WAITING", gate.missing(0.5).state)
        gate.observe(_observation(1.0), 1.0)
        gate.observe(_observation(3.1), 3.1)

        result = gate.missing(3.2)

        self.assertEqual("FAILED", result.state)
        self.assertEqual("MODEL_MISSING", result.reason)

    def test_complete_latch_allows_physical_grasp_to_move_brick(self):
        gate = BrickStabilityGate(_config())
        gate.observe(_observation(1.0), 1.0)
        gate.observe(_observation(3.1), 3.1)
        complete = gate.complete(3.2)
        after_lift = gate.observe(_observation(4.0, z=0.20), 4.0)

        self.assertEqual("COMPLETE", complete.state)
        self.assertEqual("COMPLETE", after_lift.state)

    def test_t0_latch_is_one_way_and_records_boundary(self):
        gate = BrickStabilityGate(_config())
        gate.observe(_observation(1.0), 1.0)
        gate.observe(_observation(3.1), 3.1)

        latched = gate.mark_t0(3.2)
        repeated = gate.mark_t0(3.3)
        after_tip = gate.observe(
            _observation(3.4, roll=math.radians(20.0)), 3.4)

        self.assertEqual("COMPLETE", latched.state)
        self.assertEqual("T0_LATCHED", latched.reason)
        self.assertEqual(3.2, latched.audit["t0_ros_time"])
        self.assertEqual("COMPLETE", repeated.state)
        self.assertEqual(3.2, repeated.audit["t0_ros_time"])
        self.assertEqual("COMPLETE", after_tip.state)
        self.assertEqual("T0_LATCHED", after_tip.reason)

    def test_nonfinite_observation_is_rejected(self):
        gate = BrickStabilityGate(_config())
        result = gate.observe(_observation(1.0, z=float("nan")), 1.0)
        self.assertEqual("WAITING", result.state)
        self.assertEqual("NONFINITE", result.reason)


if __name__ == "__main__":
    unittest.main()
