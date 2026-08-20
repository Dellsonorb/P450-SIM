#!/usr/bin/env python3
"""Bounded ROS smoke for valid, stale, invalid, and missing-TF cases."""

import json
import math
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


class M2SmokeProbe(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.outputs = []
        self.statuses = []
        self.missing_outputs = []
        self.missing_statuses = []
        self.subscribers = []
        self.subscribers.append(rospy.Subscriber(
            "/ground_pick/known_brick_pose", PoseStamped,
            lambda message: self._append(self.outputs, message), queue_size=10,
        ))
        self.subscribers.append(rospy.Subscriber(
            "/ground_pick/aerial_bridge/status", String,
            lambda message: self._append_json(self.statuses, message), queue_size=20,
        ))
        self.subscribers.append(rospy.Subscriber(
            "/m2_smoke/missing/output", PoseStamped,
            lambda message: self._append(self.missing_outputs, message), queue_size=10,
        ))
        self.subscribers.append(rospy.Subscriber(
            "/m2_smoke/missing/status", String,
            lambda message: self._append_json(self.missing_statuses, message), queue_size=20,
        ))
        self.pose_pub = rospy.Publisher(
            "/m1_aerial_brick_pose/brick_pose", PoseStamped, queue_size=10
        )
        self.quality_pub = rospy.Publisher(
            "/m1_aerial_brick_pose/quality_status", String, queue_size=10
        )
        self.viewpoint_pub = rospy.Publisher(
            "/m1/viewpoint_state", String, queue_size=1, latch=True
        )
        self.missing_pose_pub = rospy.Publisher(
            "/m2_smoke/missing/brick_pose", PoseStamped, queue_size=10
        )
        self.missing_quality_pub = rospy.Publisher(
            "/m2_smoke/missing/quality", String, queue_size=10
        )
        self._wait_for_connections()

    def _append(self, collection, message):
        with self.lock:
            collection.append(message)

    def _append_json(self, collection, message):
        with self.lock:
            collection.append(json.loads(message.data))

    def _wait_for_connections(self):
        publishers = (
            self.pose_pub, self.quality_pub,
            self.missing_pose_pub, self.missing_quality_pub,
        )
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            inputs_ready = all(
                publisher.get_num_connections() > 0 for publisher in publishers
            )
            outputs_ready = all(
                subscriber.get_num_connections() > 0
                for subscriber in self.subscribers
            )
            if inputs_ready and outputs_ready:
                return
            rospy.sleep(0.05)
        self.fail("bridge input subscribers did not connect")

    @staticmethod
    def _messages(stamp, seq, frame_id="world", quaternion=None):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.seq = seq
        pose.header.frame_id = frame_id
        pose.pose.position.x = 1.0
        pose.pose.position.y = 2.0
        pose.pose.position.z = 0.03
        quaternion = quaternion or (0.0, 0.0, math.sin(0.2), math.cos(0.2))
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = quaternion
        quality = String(data=json.dumps({
            "state": "VALID",
            "measurement_stamp_secs": int(stamp.secs),
            "measurement_stamp_nsecs": int(stamp.nsecs),
            "measurement_stamp": stamp.to_sec(),
            "source_seq": int(seq),
            "viewpoint": "smoke_view",
            "x": 1.0,
            "y": 2.0,
            "z": 0.03,
            "yaw": 0.4,
        }, sort_keys=True))
        return pose, quality

    @staticmethod
    def _publish_pair(pose_pub, quality_pub, pose, quality):
        pose_pub.publish(pose)
        payload = json.loads(quality.data)
        payload["source_seq"] = int(pose.header.seq)
        quality.data = json.dumps(payload, sort_keys=True)
        rospy.sleep(0.03)
        quality_pub.publish(quality)

    def _wait_status(self, collection, reason, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            with self.lock:
                matches = [item for item in collection if item.get("reason") == reason]
            if matches:
                return matches[-1]
            rospy.sleep(0.02)
        self.fail("timed out waiting for status reason {}".format(reason))

    def _wait_output_count(self, collection, expected, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            with self.lock:
                count = len(collection)
            if count >= expected:
                return
            rospy.sleep(0.02)
        with self.lock:
            statuses = list(self.statuses)
        self.fail("timed out waiting for {} outputs; got {}; statuses={}".format(
            expected, count, json.dumps(statuses, sort_keys=True)
        ))

    def test_exact_four_cases(self):
        results = {}
        self.viewpoint_pub.publish(String(data="IDLE:must_not_gate"))

        valid_stamp = rospy.Time.now()
        valid_pose, valid_quality = self._messages(valid_stamp, 101)
        self._publish_pair(self.pose_pub, self.quality_pub, valid_pose, valid_quality)
        self._wait_output_count(self.outputs, 1)
        published = self.outputs[-1]
        published_status = self._wait_status(self.statuses, "VALID")
        expected_position = (1.17597348, 1.72778015, -0.02)
        self.assertEqual("odom", published.header.frame_id)
        self.assertEqual(valid_pose.header.stamp, published.header.stamp)
        self.assertEqual(valid_pose.header.seq, published_status["source_seq"])
        self.assertEqual(published.header.seq, published_status["output_seq"])
        for actual, expected in zip(
            (published.pose.position.x, published.pose.position.y,
             published.pose.position.z), expected_position
        ):
            self.assertAlmostEqual(expected, actual, places=5)
        self.assertGreater(abs(published.pose.position.x - valid_pose.pose.position.x), 0.1)
        self.assertEqual("PUBLISHED", published_status["state"])
        self.assertEqual("IDLE:must_not_gate", published_status["audit_viewpoint_state"])
        results["valid"] = {
            "state": "PUBLISHED",
            "frame_id": published.header.frame_id,
            "stamp": published.header.stamp.to_sec(),
            "seq": published.header.seq,
            "source_seq": published_status["source_seq"],
            "output_seq": published_status["output_seq"],
            "position": [published.pose.position.x, published.pose.position.y,
                         published.pose.position.z],
            "expected_position": list(expected_position),
        }

        output_count = len(self.outputs)
        stale_stamp = rospy.Time.now() - rospy.Duration(5.0)
        stale_pose, stale_quality = self._messages(stale_stamp, 102)
        self._publish_pair(self.pose_pub, self.quality_pub, stale_pose, stale_quality)
        stale_status = self._wait_status(self.statuses, "STALE")
        rospy.sleep(0.15)
        self.assertEqual(output_count, len(self.outputs))
        results["stale"] = {"state": stale_status["state"], "reason": "STALE"}

        invalid_stamp = rospy.Time.now()
        invalid_pose, invalid_quality = self._messages(
            invalid_stamp, 103, quaternion=(0.0, 0.0, 0.0, 0.0)
        )
        self._publish_pair(self.pose_pub, self.quality_pub, invalid_pose, invalid_quality)
        invalid_status = self._wait_status(self.statuses, "INVALID_QUATERNION")
        rospy.sleep(0.15)
        self.assertEqual(output_count, len(self.outputs))
        results["invalid"] = {
            "state": invalid_status["state"], "reason": "INVALID_QUATERNION"
        }

        missing_stamp = rospy.Time.now()
        missing_pose, missing_quality = self._messages(
            missing_stamp, 104, frame_id="world_missing"
        )
        self._publish_pair(
            self.missing_pose_pub, self.missing_quality_pub,
            missing_pose, missing_quality,
        )
        missing_status = self._wait_status(self.missing_statuses, "TF_MISSING")
        rospy.sleep(0.15)
        self.assertEqual(0, len(self.missing_outputs))
        results["tf_missing"] = {
            "state": missing_status["state"], "reason": "TF_MISSING"
        }

        print("M2_SMOKE_RESULT=" + json.dumps(results, sort_keys=True))


if __name__ == "__main__":
    rospy.init_node("m2_smoke_probe")
    rostest.rosrun("aerial_ground_bridge", "m2_smoke_probe", M2SmokeProbe)
