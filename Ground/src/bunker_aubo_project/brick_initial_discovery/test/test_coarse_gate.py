from __future__ import division

import math
import unittest

from brick_initial_discovery.coarse_gate import CoarsePoseGate, PoseSample


class CoarsePoseGateTest(unittest.TestCase):
    def sample(self, stamp, x=1.5, y=0.2, z=0.0265, yaw=0.4,
               points=1200):
        return PoseSample(stamp, x, y, z, yaw, points)

    def test_accepts_stable_fresh_samples_and_uses_pi_yaw_symmetry(self):
        gate = CoarsePoseGate(min_samples=5, min_span=0.25,
                              max_xy_spread=0.08, max_z_spread=0.04,
                              max_yaw_spread=0.20, min_points=300)
        samples = [
            self.sample(10.00, x=1.50, y=0.20, yaw=0.02),
            self.sample(10.08, x=1.51, y=0.19, yaw=math.pi - 0.01),
            self.sample(10.16, x=1.49, y=0.21, yaw=0.00),
            self.sample(10.24, x=1.50, y=0.20, yaw=math.pi + 0.01),
            self.sample(10.32, x=1.50, y=0.20, yaw=-0.02),
        ]
        result = gate.evaluate(samples, not_before=9.9)
        self.assertTrue(result.accepted, result.reason)
        self.assertAlmostEqual(1.50, result.x, places=2)
        self.assertLess(result.yaw_spread, 0.04)
        self.assertEqual(1200, result.min_points)
        self.assertAlmostEqual(10.32, result.stamp)

    def test_rejects_stale_nonfinite_and_low_confidence_samples(self):
        gate = CoarsePoseGate(min_samples=3, min_span=0.1,
                              max_xy_spread=0.1, max_z_spread=0.05,
                              max_yaw_spread=0.3, min_points=300)
        samples = [self.sample(1.0), self.sample(1.1, x=float('nan')),
                   self.sample(1.2, points=299), self.sample(2.0)]
        result = gate.evaluate(samples, not_before=1.5)
        self.assertFalse(result.accepted)
        self.assertEqual('insufficient_valid_samples', result.reason)

    def test_rejects_short_time_span_and_unstable_position_or_yaw(self):
        gate = CoarsePoseGate(min_samples=3, min_span=0.2,
                              max_xy_spread=0.05, max_z_spread=0.03,
                              max_yaw_spread=0.15, min_points=100)
        short = [self.sample(2.00), self.sample(2.02), self.sample(2.04)]
        self.assertEqual('insufficient_time_span',
                         gate.evaluate(short, 1.0).reason)
        unstable_xy = [self.sample(2.0), self.sample(2.1, x=1.2),
                       self.sample(2.2)]
        self.assertEqual('xy_unstable', gate.evaluate(unstable_xy, 1.0).reason)
        unstable_yaw = [self.sample(2.0, yaw=0.0),
                        self.sample(2.1, yaw=0.5),
                        self.sample(2.2, yaw=-0.5)]
        self.assertEqual('yaw_unstable',
                         gate.evaluate(unstable_yaw, 1.0).reason)


if __name__ == '__main__':
    unittest.main()
