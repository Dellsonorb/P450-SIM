#!/usr/bin/env python3
"""Delay Ground ARRIVED until the matching aerial source is safely stopped."""

import json
import time

import rospy
from std_msgs.msg import String

from task_aware_approach.approach_status_barrier import ApproachStatusBarrier


class ApproachStatusBarrierNode:
    def __init__(self):
        self.barrier = ApproachStatusBarrier()
        self.output = rospy.Publisher(
            rospy.get_param("~output_topic", "/bunker/approach_status"),
            String, queue_size=10)
        self.diagnostic = rospy.Publisher(
            rospy.get_param(
                "~diagnostic_topic", "/m5/approach_status_barrier/status"),
            String, queue_size=10, latch=True)
        rospy.Subscriber(
            rospy.get_param(
                "~input_topic", "/m5/internal_approach_status"),
            String, self._status_cb, queue_size=20)
        rospy.Subscriber(
            rospy.get_param("~release_topic", "/m5/aerial_source_quiesced"),
            String, self._release_cb, queue_size=2)
        self._audit("READY", "AWAITING_INTERNAL_STATUS")

    def _audit(self, state, reason, **fields):
        payload = {
            "state": state,
            "reason": reason,
            "status_ros_time": rospy.Time.now().to_sec(),
            "status_wall_time": time.time(),
        }
        payload.update(fields)
        encoded = json.dumps(payload, sort_keys=True)
        self.diagnostic.publish(String(data=encoded))
        rospy.loginfo("[M5_STATUS_BARRIER] %s", encoded)

    @staticmethod
    def _decode(message):
        payload = json.loads(message.data)
        if not isinstance(payload, dict):
            raise ValueError("status payload must be an object")
        return payload

    def _publish(self, payload):
        self.output.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _status_cb(self, message):
        try:
            payload = self._decode(message)
            released = self.barrier.offer(payload)
        except (TypeError, ValueError) as error:
            self._audit("REJECTED", "INVALID_INTERNAL_STATUS", detail=str(error))
            return
        for document in released:
            self._publish(document)
        if payload.get("state") == "ARRIVED" and not released:
            self._audit("HOLDING", "AWAITING_AERIAL_SOURCE_QUIESCENCE",
                        source_seq=payload.get("source_seq"),
                        measurement_stamp_secs=payload.get(
                            "measurement_stamp_secs"),
                        measurement_stamp_nsecs=payload.get(
                            "measurement_stamp_nsecs"))

    def _release_cb(self, message):
        try:
            payload = self._decode(message)
            released = self.barrier.release(payload)
        except (TypeError, ValueError) as error:
            self._audit("REJECTED", "INVALID_QUIESCENCE_KEY", detail=str(error))
            return
        if not released:
            self._audit("REJECTED", "QUIESCENCE_KEY_MISMATCH")
            return
        for document in released:
            self._publish(document)
        self._audit("RELEASED", "MATCHED_SOURCE_QUIESCENT",
                    source_seq=payload.get("source_seq"),
                    measurement_stamp_secs=payload.get(
                        "measurement_stamp_secs"),
                    measurement_stamp_nsecs=payload.get(
                        "measurement_stamp_nsecs"))


if __name__ == "__main__":
    rospy.init_node("m5_approach_status_barrier")
    ApproachStatusBarrierNode()
    rospy.spin()
