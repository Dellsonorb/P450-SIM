#!/usr/bin/env python3
import unittest

import numpy as np

from aerial_traversability.grid import (
    ColumnEvidenceGrid,
    EvidenceFrame,
    GridSpec,
)


SPEC = GridSpec(width=6.0, height=4.0, resolution=1.0)


def points_at(x, y, count, z=0.0):
    return np.repeat(np.asarray([[x, y, z]], dtype=np.float64), count, axis=0)


def empty_points():
    return np.empty((0, 3), dtype=np.float64)


def value_at(result, x, y):
    column = int(np.floor((x - result.origin_x) / result.resolution))
    row = int(np.floor((y - result.origin_y) / result.resolution))
    return int(result.values[row, column])


class ColumnEvidenceTest(unittest.TestCase):
    def test_only_endpoint_columns_receive_evidence(self):
        grid = ColumnEvidenceGrid(
            SPEC,
            min_ground_points=2,
            min_obstacle_points=2,
            window=1.0,
        )
        grid.add(
            EvidenceFrame(
                stamp=1.0,
                ground=points_at(2.05, 0.05, 2),
                obstacle=empty_points(),
            )
        )

        result = grid.render(now=1.0, center=(0.0, 0.0))

        self.assertEqual(0, value_at(result, 2.05, 0.05))
        self.assertEqual(-1, value_at(result, 1.05, 0.05))
        self.assertEqual(-1, value_at(result, 0.05, 0.05))

    def test_point_thresholds_and_occupied_override_free(self):
        grid = ColumnEvidenceGrid(
            SPEC,
            min_ground_points=3,
            min_obstacle_points=2,
            window=1.0,
        )
        grid.add(
            EvidenceFrame(
                stamp=1.0,
                ground=points_at(0.05, 0.05, 5),
                obstacle=points_at(0.05, 0.05, 2, z=0.5),
            )
        )

        result = grid.render(now=1.0, center=(0.0, 0.0))

        self.assertEqual(100, value_at(result, 0.05, 0.05))
        self.assertEqual(5, int(result.ground_counts.max()))
        self.assertEqual(2, int(result.obstacle_counts.max()))

    def test_insufficient_points_are_unknown_then_accumulate(self):
        grid = ColumnEvidenceGrid(
            SPEC,
            min_ground_points=3,
            min_obstacle_points=2,
            window=0.5,
        )
        grid.add(EvidenceFrame(1.0, points_at(0.05, 0.05, 2), empty_points()))
        self.assertEqual(
            -1, value_at(grid.render(1.0, (0.0, 0.0)), 0.05, 0.05)
        )

        grid.add(EvidenceFrame(1.1, points_at(0.05, 0.05, 1), empty_points()))

        self.assertEqual(
            0, value_at(grid.render(1.1, (0.0, 0.0)), 0.05, 0.05)
        )

    def test_old_frames_expire_to_unknown(self):
        grid = ColumnEvidenceGrid(
            SPEC,
            min_ground_points=2,
            min_obstacle_points=2,
            window=0.5,
        )
        grid.add(EvidenceFrame(1.0, points_at(0.05, 0.05, 2), empty_points()))

        result = grid.render(now=1.6, center=(0.0, 0.0))

        self.assertEqual(-1, value_at(result, 0.05, 0.05))
        self.assertEqual(0, result.frame_count)

    def test_out_of_bounds_points_are_not_clamped_to_edge(self):
        grid = ColumnEvidenceGrid(SPEC, 1, 1, window=1.0)
        grid.add(
            EvidenceFrame(
                1.0,
                points_at(3.01, 0.05, 3),
                points_at(-3.01, 0.05, 3, z=0.5),
            )
        )

        result = grid.render(1.0, (0.0, 0.0))

        self.assertTrue(np.all(result.values == -1))

    def test_reset_discards_all_prior_evidence(self):
        grid = ColumnEvidenceGrid(SPEC, 1, 1, window=1.0)
        grid.add(EvidenceFrame(1.0, points_at(0.05, 0.05, 1), empty_points()))

        grid.reset()

        result = grid.render(1.0, (0.0, 0.0))
        self.assertEqual(0, result.frame_count)
        self.assertTrue(np.all(result.values == -1))


if __name__ == "__main__":
    unittest.main()
