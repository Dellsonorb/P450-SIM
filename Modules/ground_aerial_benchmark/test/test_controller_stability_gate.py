import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.controller_stability import (  # noqa: E402
    ControllerStabilityGate,
)


class ControllerStabilityGateTest(unittest.TestCase):
    def setUp(self):
        self.gate = ControllerStabilityGate(
            ("j1", "j2"), (1.0, -1.0), minimum_delay=2.0,
            stable_duration=0.5, position_tolerance=0.08,
            velocity_tolerance=0.05, sample_max_age=0.25)
        self.gate.arm(10.0)

    def test_requires_delay_then_continuous_fresh_stability(self):
        self.assertEqual("WAITING_DELAY", self.gate.evaluate(
            11.9, 11.9, {"j1": 1.0, "j2": -1.0},
            {"j1": 0.0, "j2": 0.0}).state)
        self.assertEqual("STABILIZING", self.gate.evaluate(
            12.0, 12.0, {"j1": 1.0, "j2": -1.0},
            {"j1": 0.0, "j2": 0.0}).state)
        result = self.gate.evaluate(
            12.51, 12.51, {"j1": 1.01, "j2": -0.99},
            {"j1": 0.01, "j2": 0.01})
        self.assertEqual("READY", result.state)
        self.assertLessEqual(result.max_error, 0.08)

    def test_motion_stale_missing_and_nonfinite_samples_fail_closed(self):
        good_position = {"j1": 1.0, "j2": -1.0}
        good_velocity = {"j1": 0.0, "j2": 0.0}
        self.assertEqual("STALE_SAMPLE", self.gate.evaluate(
            12.0, 11.7, good_position, good_velocity).state)
        self.assertEqual("MISSING_JOINT", self.gate.evaluate(
            12.0, 12.0, {"j1": 1.0}, {"j1": 0.0}).state)
        self.assertEqual("INVALID_SAMPLE", self.gate.evaluate(
            12.0, 12.0, {"j1": float("nan"), "j2": -1.0},
            good_velocity).state)
        self.assertEqual("MOVING", self.gate.evaluate(
            12.0, 12.0, good_position,
            {"j1": 0.10, "j2": 0.0}).state)

    def test_unstable_sample_resets_latch_and_ready_is_one_shot(self):
        positions = {"j1": 1.0, "j2": -1.0}
        velocities = {"j1": 0.0, "j2": 0.0}
        self.gate.evaluate(12.0, 12.0, positions, velocities)
        self.assertEqual("OUT_OF_POSITION", self.gate.evaluate(
            12.3, 12.3, {"j1": 1.2, "j2": -1.0}, velocities).state)
        self.assertEqual("STABILIZING", self.gate.evaluate(
            12.4, 12.4, positions, velocities).state)
        self.assertEqual("READY", self.gate.evaluate(
            12.91, 12.91, positions, velocities).state)
        self.gate.mark_forwarded()
        self.assertEqual("FORWARDED", self.gate.evaluate(
            13.0, 13.0, positions, velocities).state)


if __name__ == "__main__":
    unittest.main()
