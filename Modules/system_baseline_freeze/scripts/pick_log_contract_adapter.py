#!/usr/bin/env python3
"""Adapt guarded-attachment wording for the immutable Ground log consumer."""

import copy
import json

import rospy
from rosgraph_msgs.msg import Log
from std_msgs.msg import String

from system_baseline_freeze.pick_log_compat import normalize_pick_log_message


class PickLogContractAdapter:
    def __init__(self):
        # Publish only the one normalized record back to the standard rosout
        # stream.  The idempotence marker prevents this subscriber/publisher
        # pair from looping, while every original log remains untouched.
        self.output = rospy.Publisher("/rosout", Log, queue_size=10)
        self.audit = rospy.Publisher(
            "/baseline/pick_log_adapter/audit", String,
            queue_size=10, latch=True)
        self.subscriber = rospy.Subscriber(
            "/rosout", Log, self._callback, queue_size=100)

    def _callback(self, message):
        if message.name != "/brick_pick_node":
            return
        normalized, audit = normalize_pick_log_message(message.msg)
        if audit["normalized"]:
            output = copy.deepcopy(message)
            output.msg = normalized
            self.output.publish(output)
            audit.update({
                "source_node": message.name,
                "source_message": message.msg,
                "normalized_message": normalized,
                "ros_time": rospy.Time.now().to_sec(),
            })
            self.audit.publish(String(data=json.dumps(audit, sort_keys=True)))
            rospy.loginfo("[PICK_LOG_COMPAT] contact-qualified attachment "
                          "contract normalized for frozen Ground status")


if __name__ == "__main__":
    rospy.init_node("pick_log_contract_adapter")
    PickLogContractAdapter()
    rospy.spin()
