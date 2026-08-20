#!/usr/bin/env python3
"""ROS adapter for the post-arm, exact-source-key M2 one-shot relay."""

import copy
import json
import threading

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from aerial_ground_bridge.bridge_core import measurement_key
from aerial_ground_bridge.one_shot import (
    OneShotRelay,
    RelayEvent,
    RelayRejected,
    is_published_bridge_status,
    parse_bridge_publication,
)


class OneShotRelayNode:
    def __init__(self):
        self.lock = threading.RLock()
        self.relay = OneShotRelay(
            calibration_id=rospy.get_param("~calibration_id"),
            source_frame=rospy.get_param("~trusted_source_frame"),
            target_frame=rospy.get_param("~target_frame"),
            cache_timeout_ns=int(float(rospy.get_param("~cache_timeout")) * 1e9),
        )
        self.output = rospy.Publisher(
            "/m2/approach_known_brick_pose", PoseStamped,
            queue_size=1, latch=False,
        )
        self.status = rospy.Publisher(
            "/m2/one_shot_relay/status", String,
            queue_size=20, latch=True,
        )
        rospy.Subscriber(
            "/ground_pick/known_brick_pose", PoseStamped,
            self._pose_cb, queue_size=20,
        )
        rospy.Subscriber(
            "/ground_pick/aerial_bridge/status", String,
            self._status_cb, queue_size=20,
        )
        rospy.Service("/m2/one_shot_relay/arm", Trigger, self._arm_cb)
        self.timer = rospy.Timer(rospy.Duration(0.05), self._expiry_cb)
        self._publish(RelayEvent("DISARMED", "AWAITING_PREFLIGHT"))

    @staticmethod
    def _now_ns():
        now = rospy.Time.now()
        return int(now.secs) * 1000000000 + int(now.nsecs)

    def _publish(self, event):
        payload = {
            "state": event.state,
            "reason": event.reason,
            "forwarded_count": self.relay.forwarded_count,
            "ignored_count": self.relay.ignored_count,
            "armed_at_ns": self.relay.armed_at_ns,
            "status_ros_time": rospy.Time.now().to_sec(),
        }
        if event.key is not None:
            payload.update({
                "measurement_stamp_secs": event.key.secs,
                "measurement_stamp_nsecs": event.key.nsecs,
                "source_seq": event.key.seq,
            })
        if self.relay.forwarded_key is not None:
            payload["forwarded_source_key"] = {
                "secs": self.relay.forwarded_key.secs,
                "nsecs": self.relay.forwarded_key.nsecs,
                "seq": self.relay.forwarded_key.seq,
            }
        self.status.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[M2_ONE_SHOT] %s", json.dumps(payload, sort_keys=True))

    def _arm_cb(self, _request):
        with self.lock:
            try:
                event = self.relay.arm(self._now_ns())
            except RelayRejected as error:
                self._publish(RelayEvent("REJECTED", error.reason))
                return TriggerResponse(False, error.detail)
            self._publish(event)
            return TriggerResponse(True, "relay armed for post-arm measurements")

    def _pose_cb(self, message):
        with self.lock:
            try:
                key = measurement_key(
                    int(message.header.stamp.secs),
                    int(message.header.stamp.nsecs),
                    int(message.header.seq),
                )
                event = self.relay.offer_pose(
                    key, message.header.frame_id, copy.deepcopy(message),
                    self._now_ns(),
                )
                if event.state == "FORWARDED":
                    self.output.publish(copy.deepcopy(event.payload))
                self._publish(event)
            except (RelayRejected, ValueError) as error:
                reason = getattr(error, "reason", "INVALID_POSE_KEY")
                self._publish(RelayEvent("REJECTED", reason))

    def _status_cb(self, message):
        with self.lock:
            try:
                if not is_published_bridge_status(message.data):
                    return
                publication = parse_bridge_publication(message.data)
                event = self.relay.offer_status(publication, self._now_ns())
                if event.state == "FORWARDED":
                    self.output.publish(copy.deepcopy(event.payload))
                self._publish(event)
            except RelayRejected as error:
                self._publish(RelayEvent("REJECTED", error.reason))

    def _expiry_cb(self, _event):
        with self.lock:
            for event in self.relay.expire(self._now_ns()):
                self._publish(event)


if __name__ == "__main__":
    rospy.init_node("m2_one_shot_relay")
    OneShotRelayNode()
    rospy.spin()
