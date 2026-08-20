#!/usr/bin/env python3

import math
import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from aerial_ground_bridge.gripper_stability import GripperStabilityWindow


class GripperStabilityWindowTest(unittest.TestCase):
    def test_requires_a_continuous_stable_window(self):
        gate = GripperStabilityWindow(
            target=0.0, position_tolerance=0.05,
            velocity_tolerance=0.10, settle_duration=0.50)
        self.assertFalse(gate.update(0.00, 0.02, 0.08))
        self.assertFalse(gate.update(0.30, 0.03, 0.04))
        self.assertFalse(gate.update(0.40, 0.07, 0.02))
        self.assertFalse(gate.update(0.70, 0.01, 0.03))
        self.assertTrue(gate.update(1.20, 0.02, 0.01))

    def test_velocity_spike_resets_the_window(self):
        gate = GripperStabilityWindow(0.0, 0.05, 0.10, 0.50)
        self.assertFalse(gate.update(1.0, 0.01, 0.02))
        self.assertFalse(gate.update(1.4, 0.01, 0.20))
        self.assertFalse(gate.update(1.7, 0.01, 0.02))
        self.assertTrue(gate.update(2.2, 0.01, 0.02))

    def test_non_finite_or_non_monotonic_samples_fail_closed(self):
        gate = GripperStabilityWindow(0.0, 0.05, 0.10, 0.50)
        self.assertFalse(gate.update(1.0, 0.01, 0.02))
        self.assertFalse(gate.update(1.2, math.nan, 0.02))
        self.assertFalse(gate.update(1.4, 0.01, 0.02))
        self.assertFalse(gate.update(1.3, 0.01, 0.02))
        self.assertFalse(gate.update(1.8, 0.01, 0.02))
        self.assertTrue(gate.update(2.31, 0.01, 0.02))

    def test_rejects_invalid_configuration(self):
        for values in (
                (0.0, 0.0, 0.1, 0.5),
                (0.0, 0.1, 0.0, 0.5),
                (0.0, 0.1, 0.1, 0.0),
                (math.nan, 0.1, 0.1, 0.5)):
            with self.assertRaises(ValueError):
                GripperStabilityWindow(*values)


if __name__ == "__main__":
    unittest.main()
