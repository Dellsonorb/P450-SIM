#!/usr/bin/env python3

import json
import math
import unittest

from aerial_ground_bridge.bridge_core import (
    BridgeRejected,
    DuplicateTracker,
    apply_planar_transform,
    measurement_key,
    parse_quality,
    quality_matches_pose,
    validate_planar_transform,
    validate_pose,
)


class BridgeCoreTest(unittest.TestCase):
    def valid_quality(self, **updates):
        payload = {
            "state": "VALID",
            "measurement_stamp_secs": 12,
            "measurement_stamp_nsecs": 34,
            "source_seq": 5,
            "viewpoint": "view_2",
            "x": 1.0,
            "y": 2.0,
            "z": 0.0265,
            "yaw": 0.4,
        }
        payload.update(updates)
        return json.dumps(payload)

    def valid_pose(self, **updates):
        values = {
            "frame_id": "world",
            "secs": 12,
            "nsecs": 34,
            "seq": 5,
            "position": (1.0, 2.0, 0.0265),
            "quaternion": (0.0, 0.0, math.sin(0.2), math.cos(0.2)),
            "now_secs": 12,
            "now_nsecs": 100,
            "trusted_frame": "world",
            "max_pose_age": 1.0,
            "future_tolerance": 0.05,
            "planar_tolerance": 0.02,
        }
        values.update(updates)
        return validate_pose(**values)

    def assert_rejected(self, reason, function, *args, **kwargs):
        with self.assertRaises(BridgeRejected) as context:
            function(*args, **kwargs)
        self.assertEqual(reason, context.exception.reason)

    def test_pose_and_quality_use_exact_integer_measurement_key(self):
        key = measurement_key(12, 34, 5)
        quality = parse_quality(self.valid_quality())
        pose = self.valid_pose()
        self.assertEqual(key, quality.key)
        self.assertEqual(key, pose.key)
        self.assertEqual("view_2", quality.viewpoint)

    def test_quality_rejects_non_valid_and_malformed_identity(self):
        self.assert_rejected(
            "QUALITY_NOT_VALID", parse_quality,
            self.valid_quality(state="REJECTED"),
        )
        self.assert_rejected(
            "INVALID_QUALITY", parse_quality,
            self.valid_quality(measurement_stamp_nsecs=1000000000),
        )
        self.assert_rejected(
            "INVALID_QUALITY", parse_quality,
            self.valid_quality(source_seq=True),
        )
        self.assert_rejected("INVALID_QUALITY", parse_quality, "not-json")

    def test_pose_rejects_zero_stale_and_future_stamp_using_ros_time(self):
        self.assert_rejected(
            "ZERO_STAMP", self.valid_pose, secs=0, nsecs=0,
        )
        self.assert_rejected(
            "STALE", self.valid_pose, secs=10, now_secs=12,
        )
        self.assert_rejected(
            "FUTURE", self.valid_pose, secs=13, now_secs=12,
        )

    def test_pose_rejects_untrusted_frame_and_nonfinite_position(self):
        self.assert_rejected(
            "UNTRUSTED_FRAME", self.valid_pose, frame_id="map",
        )
        self.assert_rejected(
            "UNTRUSTED_FRAME", self.valid_pose, frame_id="/world",
        )
        self.assert_rejected(
            "INVALID_POSITION", self.valid_pose,
            position=(float("nan"), 2.0, 0.0),
        )

    def test_pose_rejects_invalid_or_nonplanar_quaternion(self):
        self.assert_rejected(
            "INVALID_QUATERNION", self.valid_pose,
            quaternion=(0.0, 0.0, 0.0, 0.0),
        )
        self.assert_rejected(
            "INVALID_QUATERNION", self.valid_pose,
            quaternion=(0.0, 0.0, float("inf"), 1.0),
        )
        self.assert_rejected(
            "NON_PLANAR_POSE", self.valid_pose,
            quaternion=(math.sin(0.1), 0.0, 0.0, math.cos(0.1)),
        )

    def test_quality_must_match_exact_key_and_pose_values(self):
        pose = self.valid_pose()
        self.assertTrue(quality_matches_pose(
            parse_quality(self.valid_quality()), pose, 0.01, 0.01
        ))
        self.assert_rejected(
            "QUALITY_MISMATCH", quality_matches_pose,
            parse_quality(self.valid_quality(source_seq=6)), pose, 0.01, 0.01,
        )
        self.assert_rejected(
            "QUALITY_MISMATCH", quality_matches_pose,
            parse_quality(self.valid_quality(x=1.2)), pose, 0.01, 0.01,
        )

    def test_duplicate_tracker_rejects_only_previously_published_key(self):
        tracker = DuplicateTracker()
        key = measurement_key(12, 34, 5)
        tracker.ensure_new(key)
        tracker.mark_published(key)
        self.assert_rejected("DUPLICATE", tracker.ensure_new, key)

    def test_planar_transform_is_validated_and_applied(self):
        pose = self.valid_pose()
        transform_yaw = validate_planar_transform(
            (0.5, -0.25, 0.1),
            (0.0, 0.0, math.sin(0.15), math.cos(0.15)),
            0.02,
        )
        output = apply_planar_transform(
            pose, (0.5, -0.25, 0.1), transform_yaw, "odom"
        )
        self.assertEqual("odom", output.frame_id)
        self.assertEqual(pose.key, output.key)
        self.assertAlmostEqual(0.7, output.yaw, places=9)
        self.assertAlmostEqual(0.864296, output.position[0], places=5)
        self.assertAlmostEqual(1.956193, output.position[1], places=5)
        self.assertAlmostEqual(0.1265, output.position[2], places=6)
        self.assertAlmostEqual(1.0, sum(value * value for value in output.quaternion), places=9)

    def test_transform_rejects_invalid_or_nonplanar_values(self):
        self.assert_rejected(
            "INVALID_TF", validate_planar_transform,
            (float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), 0.02,
        )
        self.assert_rejected(
            "INVALID_TF", validate_planar_transform,
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 0.02,
        )
        self.assert_rejected(
            "NON_PLANAR_TF", validate_planar_transform,
            (0.0, 0.0, 0.0),
            (0.0, math.sin(0.1), 0.0, math.cos(0.1)), 0.02,
        )


if __name__ == "__main__":
    unittest.main()
