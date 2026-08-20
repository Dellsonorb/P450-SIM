#!/usr/bin/env python3
import math
import unittest

from task_aware_approach.model import MeasurementKey

try:
    from task_aware_approach.source_key_relay import (
        SourceKeyRelayRejected,
        validate_restamped_pair,
    )
    IMPORT_ERROR = None
except ImportError as error:
    IMPORT_ERROR = error


class SourceKeyRelayTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(IMPORT_ERROR, str(IMPORT_ERROR))
        self.source = MeasurementKey(31, 792000000, 1)
        self.request = MeasurementKey(45, 100000000, 1)
        self.pose = (1.38, 0.15, 0.028, 0.0, 0.0, 0.17, 0.985)

    def validate(self, **overrides):
        values = {
            "source_key": self.source,
            "source_frame": "odom",
            "source_pose": self.pose,
            "request_key": self.request,
            "request_frame": "odom",
            "request_pose": self.pose,
            "trusted_frame": "odom",
            "max_ros_delay": 60.0,
            "pose_tolerance": 1e-9,
        }
        values.update(overrides)
        return validate_restamped_pair(**values)

    def test_restores_original_measurement_key_after_frozen_ground_restamp(self):
        self.assertEqual(self.source, self.validate())

    def test_rejects_unrelated_or_mutated_ground_request(self):
        cases = (
            {"request_key": MeasurementKey(45, 100000000, 2)},
            {"request_frame": "map"},
            {"source_frame": "world"},
            {"request_pose": self.pose[:2] + (self.pose[2] + 0.001,) + self.pose[3:]},
            {"request_pose": self.pose[:-1] + (math.nan,)},
        )
        for values in cases:
            with self.subTest(values=values), self.assertRaises(SourceKeyRelayRejected):
                self.validate(**values)

    def test_rejects_backward_or_excessively_delayed_restamp(self):
        with self.assertRaises(SourceKeyRelayRejected):
            self.validate(request_key=MeasurementKey(30, 0, 1))
        with self.assertRaises(SourceKeyRelayRejected):
            self.validate(request_key=MeasurementKey(92, 0, 1))

    def test_zero_source_measurement_stamp_is_never_restored(self):
        with self.assertRaises(SourceKeyRelayRejected):
            self.validate(source_key=MeasurementKey(0, 0, 1))


if __name__ == "__main__":
    unittest.main()
