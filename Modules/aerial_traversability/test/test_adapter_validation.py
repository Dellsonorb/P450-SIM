#!/usr/bin/env python3
import unittest
import warnings
from pathlib import Path

import numpy as np

from aerial_traversability.validation import (
    finite_nonzero_points,
    validate_frame,
    validate_stamp,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NODE = PACKAGE_ROOT / "scripts" / "livox_custom_to_pointcloud2_node.py"


class AdapterValidationTest(unittest.TestCase):
    def test_filters_zero_short_and_nonfinite_returns(self):
        xyz = np.asarray(
            [
                [1.0, 2.0, 3.0],
                [0.0, 0.0, 0.0],
                [0.05, 0.0, 0.0],
                [np.nan, 1.0, 1.0],
                [1.0, np.inf, 1.0],
            ],
            dtype=np.float64,
        )

        with warnings.catch_warnings():
            warnings.simplefilter("error", RuntimeWarning)
            filtered = finite_nonzero_points(xyz, minimum_range=0.1)

        np.testing.assert_allclose([[1.0, 2.0, 3.0]], filtered)

    def test_measurement_age_rejects_zero_stale_and_future(self):
        self.assertEqual("ZERO_STAMP", validate_stamp(10.0, 0.0, 0.5, 0.05))
        self.assertEqual("STALE", validate_stamp(10.0, 9.0, 0.5, 0.05))
        self.assertEqual("FUTURE", validate_stamp(10.0, 10.2, 0.5, 0.05))
        self.assertEqual("VALID", validate_stamp(10.0, 9.8, 0.5, 0.05))

    def test_frame_validation_normalizes_leading_slash_only(self):
        self.assertEqual("VALID", validate_frame("/uav1/lidar_link", "uav1/lidar_link"))
        self.assertEqual("EMPTY_FRAME", validate_frame("", "uav1/lidar_link"))
        self.assertEqual("UNEXPECTED_FRAME", validate_frame("base_link", "uav1/lidar_link"))

    def test_node_preserves_source_header_and_publishes_standard_type(self):
        self.assertTrue(NODE.is_file(), "missing Livox adapter")
        source = NODE.read_text(encoding="utf-8")
        self.assertIn("PointCloud2", source)
        self.assertIn("output.header = message.header", source)
        self.assertIn('"/uav1/livox/lidar"', source)
        self.assertIn('"/m5/aerial_points"', source)
        self.assertNotIn("output.header.stamp = rospy.Time.now()", source)
        self.assertNotIn("lookup_transform", source)
        self.assertIn('"received_ros_time"', source)
        self.assertNotIn('"wall_received"', source)


if __name__ == "__main__":
    unittest.main()
