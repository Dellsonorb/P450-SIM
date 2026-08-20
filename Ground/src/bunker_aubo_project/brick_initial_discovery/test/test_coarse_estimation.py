from __future__ import division

import math
import unittest

import numpy as np

from brick_initial_discovery.coarse_estimation import estimate_coarse_box


class CoarseEstimationTest(unittest.TestCase):
    def box_points(self, center=(1.4, -0.25, 0.0265), yaw=0.55):
        along = np.linspace(-0.115, 0.115, 31)
        across = np.linspace(-0.052, 0.052, 17)
        local = np.array([(x, y, 0.053) for x in along for y in across])
        rotation = np.array([[math.cos(yaw), -math.sin(yaw)],
                             [math.sin(yaw), math.cos(yaw)]])
        local[:, :2] = np.dot(local[:, :2], rotation.T)
        local[:, 0] += center[0]
        local[:, 1] += center[1]
        return local

    def test_recovers_center_height_and_axis_from_visible_top(self):
        result = estimate_coarse_box(self.box_points(), 0.240, 0.115,
                                     0.053, min_points=250,
                                     min_top_points=50)
        self.assertAlmostEqual(1.4, result.x, places=3)
        self.assertAlmostEqual(-0.25, result.y, places=3)
        self.assertAlmostEqual(0.0265, result.z, places=3)
        delta = 0.5 * math.atan2(math.sin(2 * (result.yaw - 0.55)),
                                 math.cos(2 * (result.yaw - 0.55)))
        self.assertLess(abs(delta), 0.01)
        self.assertGreater(result.length_coverage, 0.9)

    def test_side_up_recovers_center_from_actual_top_and_height(self):
        points = self.box_points(center=(1.4, -0.25, 0.0575), yaw=0.55)
        # Replace the flat 104 mm sampled width and 53 mm top height with the
        # physical side-up 53 mm sampled width and 115 mm top height.
        center = np.array((1.4, -0.25))
        local_xy = points[:, :2] - center
        major = np.array((math.cos(0.55), math.sin(0.55)))
        minor = np.array((-major[1], major[0]))
        major_projection = np.dot(local_xy, major)
        minor_projection = np.dot(local_xy, minor) * (0.050 / 0.104)
        points[:, :2] = (center + np.outer(major_projection, major) +
                         np.outer(minor_projection, minor))
        points[:, 2] = 0.115
        result = estimate_coarse_box(points, 0.240, 0.053, 0.115,
                                     min_points=250, min_top_points=50)
        self.assertAlmostEqual(0.0575, result.z, places=3)
        self.assertGreater(result.width_coverage, 0.9)

    def test_rejects_too_few_points_and_inadequate_dimension_coverage(self):
        with self.assertRaises(ValueError) as caught:
            estimate_coarse_box(self.box_points()[:100], 0.240, 0.115,
                                0.053, min_points=250)
        self.assertIn('not enough points', str(caught.exception))
        tiny = self.box_points()[:300].copy()
        tiny[:, :2] = 0.05 * tiny[:, :2]
        with self.assertRaises(ValueError) as caught:
            estimate_coarse_box(tiny, 0.240, 0.115, 0.053,
                                min_points=250)
        self.assertIn('dimension coverage', str(caught.exception))


if __name__ == '__main__':
    unittest.main()
