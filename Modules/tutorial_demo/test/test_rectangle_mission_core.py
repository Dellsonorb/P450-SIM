#!/usr/bin/env python3

import math
import unittest

import numpy as np

from Modules.tutorial_demo.basic.p450_rectangle_mapping.scripts.rectangle_mission_core import (
    MissionConfig,
    MissionState,
    RectangleMission,
    build_rectangle_waypoints,
    compute_metrics,
    rigid_align,
)


class RectangleMissionCoreTest(unittest.TestCase):
    def test_builds_closed_four_meter_rectangle(self):
        points = build_rectangle_waypoints(
            side_length=4.0, height=1.5, origin_x=0.0, origin_y=-1.0
        )
        self.assertEqual(
            [(0.0, -1.0, 1.5), (4.0, -1.0, 1.5), (4.0, 3.0, 1.5),
             (0.0, 3.0, 1.5), (0.0, -1.0, 1.5)],
            points,
        )

        for first, second in zip(points, points[1:]):
            self.assertAlmostEqual(4.0, math.dist(first, second))

    def test_arrival_requires_continuous_dwell(self):
        mission = RectangleMission(MissionConfig(corner_hover_time=2.0))
        mission.begin_route(now=10.0)

        self.assertFalse(mission.observe_position((0.1, -1.0, 1.5), now=10.0))
        self.assertFalse(mission.observe_position((0.1, -1.0, 1.5), now=11.9))
        self.assertTrue(mission.observe_position((0.1, -1.0, 1.5), now=12.0))
        self.assertEqual(1, mission.waypoint_index)

    def test_leaving_tolerance_resets_dwell_timer(self):
        mission = RectangleMission(MissionConfig(corner_hover_time=2.0))
        mission.begin_route(now=0.0)
        mission.observe_position((0.0, -1.0, 1.5), now=0.0)
        mission.observe_position((1.0, 0.0, 1.5), now=1.0)

        self.assertFalse(mission.observe_position((0.0, -1.0, 1.5), now=2.0))
        self.assertFalse(mission.observe_position((0.0, -1.0, 1.5), now=3.9))
        self.assertTrue(mission.observe_position((0.0, -1.0, 1.5), now=4.0))

    def test_waypoint_timeout_requests_abort(self):
        mission = RectangleMission(MissionConfig(waypoint_timeout=30.0))
        mission.begin_route(now=5.0)

        mission.observe_position((2.0, 2.0, 1.5), now=35.1)

        self.assertEqual(MissionState.ABORTING, mission.state)
        self.assertEqual("waypoint_timeout", mission.failure_reason)

    def test_rigid_alignment_removes_rotation_and_translation(self):
        reference = np.array([[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]])
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        measured = reference.dot(rotation.T) + np.array([5., -2., 3.])

        aligned = rigid_align(measured, reference)

        np.testing.assert_allclose(reference, aligned, atol=1e-9)

    def test_metrics_report_closure_and_aligned_rmse(self):
        ground_truth = [(0., 0., 0.), (4., 0., 0.), (4., 4., 0.), (0., 4., 0.), (0., 0., 0.)]
        fast_lio = [(10., 3., 1.), (14., 3., 1.), (14., 7., 1.), (10., 7., 1.), (10.1, 3., 1.)]
        px4 = [(0., 0., 1.5), (4., 0., 1.5), (4., 4., 1.5), (0., 4., 1.5), (0.05, 0., 1.5)]

        metrics = compute_metrics(px4, fast_lio, ground_truth)

        self.assertAlmostEqual(0.05, metrics["px4_closure_error_m"], places=6)
        self.assertAlmostEqual(0.1, metrics["fast_lio_closure_error_m"], places=6)
        self.assertTrue(math.isfinite(metrics["fast_lio_aligned_rmse_m"]))
        self.assertLess(metrics["fast_lio_aligned_rmse_m"], 0.06)


if __name__ == "__main__":
    unittest.main()
