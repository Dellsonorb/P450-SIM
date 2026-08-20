#!/usr/bin/env python3
"""Restore M1/M2 measurement identity after frozen Ground restamps its request."""

import copy
import json
import math
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from task_aware_approach.model import MeasurementKey
from task_aware_approach.source_key_relay import (
    SourceKeyRelayRejected,
    validate_restamped_pair,
)


class RestampedSourceKeyRelayNode:
    def __init__(self):
        self.source_topic = rospy.get_param("~source_topic", "/m3/coarse_pose")
        self.request_topic = rospy.get_param(
            "~request_topic", "/m2/approach_known_brick_pose")
        self.output_topic = rospy.get_param(
            "~output_topic", "/m4/keyed_approach_known_brick_pose")
        self.status_topic = rospy.get_param(
            "~status_topic", "/m4/source_key_relay_status")
        self.trusted_frame = rospy.get_param("~trusted_frame", "odom")
        self.max_ros_delay = float(rospy.get_param("~max_ros_delay", 60.0))
        self.pose_tolerance = float(rospy.get_param("~pose_tolerance", 1e-9))
        self.pair_timeout = float(rospy.get_param("~pair_timeout", 10.0))
        if (not math.isfinite(self.pair_timeout) or self.pair_timeout <= 0.0):
            raise rospy.ROSInitException("source-key pair_timeout is invalid")

        self.lock = threading.RLock()
        self.sources = {}
        self.requests = {}
        self.processed = set()
        self.output = rospy.Publisher(
            self.output_topic, PoseStamped, queue_size=1, latch=False)
        self.status = rospy.Publisher(
            self.status_topic, String, queue_size=20, latch=True)
        rospy.Subscriber(
            self.source_topic, PoseStamped, self._source_cb, queue_size=5)
        rospy.Subscriber(
            self.request_topic, PoseStamped, self._request_cb, queue_size=5)
        self.timer = rospy.Timer(rospy.Duration(0.1), self._expiry_cb)
        self._publish("READY", "AWAITING_SOURCE_AND_GROUND_REQUEST")

    @staticmethod
    def _key(message):
        return MeasurementKey(
            int(message.header.stamp.secs), int(message.header.stamp.nsecs),
            int(message.header.seq))

    @staticmethod
    def _pose(message):
        position = message.pose.position
        orientation = message.pose.orientation
        return (
            position.x, position.y, position.z,
            orientation.x, orientation.y, orientation.z, orientation.w,
        )

    def _publish(self, state, reason, source_key=None, request_key=None):
        payload = {
            "state": state,
            "reason": reason,
            "status_ros_time": rospy.Time.now().to_sec(),
            "status_wall_time": time.time(),
        }
        if source_key is not None:
            payload.update({
                "measurement_stamp_secs": source_key.secs,
                "measurement_stamp_nsecs": source_key.nsecs,
                "source_seq": source_key.seq,
            })
        if request_key is not None:
            payload["ground_request_stamp_secs"] = request_key.secs
            payload["ground_request_stamp_nsecs"] = request_key.nsecs
        self.status.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[M4_SOURCE_KEY] %s", json.dumps(payload, sort_keys=True))

    def _offer(self, kind, message):
        try:
            key = self._key(message)
        except ValueError as error:
            self._publish("REJECTED", "INVALID_{}_KEY:{}".format(
                kind.upper(), error))
            return
        with self.lock:
            if key.seq in self.processed:
                self._publish("DUPLICATE_IGNORED", "SOURCE_SEQ", key)
                return
            cache = self.sources if kind == "source" else self.requests
            if key.seq in cache:
                self.processed.add(key.seq)
                self.sources.pop(key.seq, None)
                self.requests.pop(key.seq, None)
                self._publish("REJECTED", "{}_SEQ_COLLISION".format(
                    kind.upper()), key)
                return
            cache[key.seq] = (copy.deepcopy(message), time.monotonic())
            self._try_pair_locked(key.seq)

    def _source_cb(self, message):
        self._offer("source", message)

    def _request_cb(self, message):
        self._offer("request", message)

    def _try_pair_locked(self, seq):
        if seq not in self.sources or seq not in self.requests:
            return
        source = self.sources.pop(seq)[0]
        request = self.requests.pop(seq)[0]
        self.processed.add(seq)
        try:
            source_key = self._key(source)
            request_key = self._key(request)
            validate_restamped_pair(
                source_key=source_key,
                source_frame=source.header.frame_id,
                source_pose=self._pose(source),
                request_key=request_key,
                request_frame=request.header.frame_id,
                request_pose=self._pose(request),
                trusted_frame=self.trusted_frame,
                max_ros_delay=self.max_ros_delay,
                pose_tolerance=self.pose_tolerance,
            )
            output = copy.deepcopy(request)
            output.header = copy.deepcopy(source.header)
            self.output.publish(output)
            self._publish("RESTORED", "VALID_GROUND_HANDSHAKE",
                          source_key, request_key)
        except (SourceKeyRelayRejected, ValueError) as error:
            reason = getattr(error, "reason", str(error))
            self._publish("REJECTED", reason)

    def _expiry_cb(self, _event):
        now = time.monotonic()
        expired = []
        with self.lock:
            for seq in set(self.sources) | set(self.requests):
                times = []
                if seq in self.sources:
                    times.append(self.sources[seq][1])
                if seq in self.requests:
                    times.append(self.requests[seq][1])
                if times and now - min(times) > self.pair_timeout:
                    source = self.sources.pop(seq, (None, None))[0]
                    request = self.requests.pop(seq, (None, None))[0]
                    self.processed.add(seq)
                    expired.append((source, request))
        for source, request in expired:
            key = self._key(source or request)
            self._publish("REJECTED", "PAIR_TIMEOUT", key)


if __name__ == "__main__":
    rospy.init_node("m4_restamped_source_key_relay")
    RestampedSourceKeyRelayNode()
    rospy.spin()
