#!/usr/bin/env python3
import math
import unittest
import warnings

import numpy as np

from aerial_traversability.plane import (
    PlaneConfig,
    PlaneModel,
    PointCloudWindow,
    classify_by_height,
    fit_ground_plane,
)


def make_grid(function, count=15):
    axis = np.linspace(-1.5, 1.5, count)
    return np.asarray(
        [[x, y, function(x, y)] for x in axis for y in axis],
        dtype=np.float64,
    )


CONFIG = PlaneConfig(
    max_iterations=160,
    distance_threshold=0.025,
    max_tilt=math.radians(12.0),
    expected_ground_z=0.0,
    max_ground_height_error=0.20,
    min_inliers=50,
    min_inlier_ratio=0.30,
    max_residual=0.02,
    random_seed=17,
)
FLAT_PLANE = PlaneModel(
    normal=np.asarray([0.0, 0.0, 1.0]),
    offset=0.0,
)


class PlaneTest(unittest.TestCase):
    def test_point_cloud_window_uses_the_existing_evidence_horizon(self):
        window = PointCloudWindow(0.5)
        first = np.asarray([[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        second = np.asarray([[3.0, 0.0, 0.0]])
        third = np.asarray([[4.0, 0.0, 0.0]])

        np.testing.assert_allclose(first, window.add(1.0, first))
        self.assertEqual(3, window.add(1.3, second).shape[0])
        active = window.add(1.6, third)

        np.testing.assert_allclose(np.vstack((second, third)), active)
        self.assertEqual(2, window.frame_count)

    def test_point_cloud_window_reset_discards_previous_task_region(self):
        window = PointCloudWindow(0.5)
        window.add(1.0, np.asarray([[1.0, 0.0, 0.0]]))

        window.reset()

        self.assertEqual(0, window.frame_count)

    def test_fits_small_tilt_ground_among_obstacles(self):
        ground = make_grid(lambda x, y: 0.01 * x - 0.015 * y)
        obstacles = np.asarray(
            [[0.3, 0.2, 0.45], [0.3, 0.2, 0.55]] * 20,
            dtype=np.float64,
        )

        with warnings.catch_warnings():
            warnings.simplefilter("error", RuntimeWarning)
            result = fit_ground_plane(
                np.vstack((ground, obstacles)), (0.0, 0.0), CONFIG
            )

        self.assertTrue(result.valid)
        self.assertEqual("VALID", result.reason)
        self.assertLess(result.tilt, math.radians(5.0))
        self.assertGreater(result.inlier_count, 200)
        self.assertLess(abs(result.center_height), 0.01)

    def test_dense_vertical_barrier_does_not_starve_expected_ground_sampling(self):
        runtime_config = PlaneConfig(
            max_iterations=100,
            distance_threshold=0.04,
            max_tilt=math.radians(10.0),
            expected_ground_z=0.0,
            max_ground_height_error=0.20,
            min_inliers=120,
            min_inlier_ratio=0.08,
            max_residual=0.035,
            random_seed=17,
        )
        rng = np.random.RandomState(0)
        ground = np.column_stack(
            (
                rng.uniform(0.0, 6.0, 120),
                rng.uniform(-3.0, 3.0, 120),
                rng.normal(0.0, 0.004, 120),
            )
        )
        barrier = np.column_stack(
            (
                rng.normal(4.8, 0.003, 300),
                rng.uniform(-1.8, 1.8, 300),
                rng.uniform(0.0, 0.6, 300),
            )
        )
        points = np.vstack((ground, barrier))
        rng.shuffle(points)

        result = fit_ground_plane(points, (3.0, 0.0), runtime_config)

        self.assertTrue(result.valid)
        self.assertLess(abs(result.center_height), 0.02)
        self.assertLess(result.tilt, math.radians(2.0))

    def test_prefers_clean_supported_ground_over_larger_noisy_nuisance_plane(self):
        runtime_config = PlaneConfig(
            max_iterations=300,
            distance_threshold=0.04,
            max_tilt=math.radians(10.0),
            expected_ground_z=0.0,
            max_ground_height_error=0.20,
            min_inliers=120,
            min_inlier_ratio=0.08,
            max_residual=0.035,
            random_seed=17,
        )
        rng = np.random.RandomState(8)
        ground = np.column_stack(
            (
                rng.uniform(0.0, 6.0, 610),
                rng.uniform(-3.0, 3.0, 610),
                rng.normal(0.0, 0.003, 610),
            )
        )
        nuisance_x = rng.uniform(0.0, 6.0, 800)
        nuisance = np.column_stack(
            (
                nuisance_x,
                rng.uniform(-3.0, 3.0, 800),
                0.07 * (nuisance_x - 3.0)
                + 0.10
                + rng.normal(0.0, 0.010, 800),
            )
        )
        points = np.vstack((ground, nuisance))
        rng.shuffle(points)

        result = fit_ground_plane(points, (3.0, 0.0), runtime_config)

        self.assertTrue(result.valid)
        self.assertLess(abs(result.center_height), 0.02)
        self.assertLess(result.tilt, math.radians(2.0))
        self.assertLess(result.residual, 0.012)

    def test_rejects_plane_when_tilt_is_invalid(self):
        steep = make_grid(lambda x, _y: 0.7 * x)

        result = fit_ground_plane(steep, (0.0, 0.0), CONFIG)

        self.assertFalse(result.valid)
        self.assertEqual("GROUND_TILT", result.reason)

    def test_rejects_insufficient_ground_support(self):
        result = fit_ground_plane(
            make_grid(lambda _x, _y: 0.0, count=2), (0.0, 0.0), CONFIG
        )

        self.assertFalse(result.valid)
        self.assertEqual("INSUFFICIENT_GROUND_SUPPORT", result.reason)

    def test_classifies_ground_obstacle_and_ambiguous_height(self):
        points = np.asarray(
            [[0.0, 0.0, 0.03], [0.0, 0.0, 0.07], [0.0, 0.0, 0.30]],
            dtype=np.float64,
        )

        classified = classify_by_height(
            points,
            FLAT_PLANE,
            ground_tolerance=0.06,
            min_obstacle_height=0.08,
            max_obstacle_height=2.0,
        )

        self.assertEqual([0], classified.ground_indices.tolist())
        self.assertEqual([2], classified.obstacle_indices.tolist())
        self.assertEqual([1], classified.ignored_indices.tolist())

    def test_filters_nonfinite_points_before_fitting(self):
        ground = make_grid(lambda _x, _y: 0.0)
        contaminated = np.vstack((ground, [[np.nan, 0.0, 0.0]]))

        result = fit_ground_plane(contaminated, (0.0, 0.0), CONFIG)

        self.assertTrue(result.valid)
        self.assertEqual(ground.shape[0], result.input_count)


if __name__ == "__main__":
    unittest.main()
