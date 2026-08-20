#!/usr/bin/env python3
"""Run an immutable Ground Python node after phase and valid ROS clock."""

import argparse
import json
import runpy
import sys
import threading
import time

import rospy
from std_msgs.msg import String


def _state(message):
    try:
        payload = json.loads(message.data)
    except (TypeError, ValueError):
        return message.data
    return str(payload.get("state", "")) if isinstance(payload, dict) else ""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("script")
    parser.add_argument("--topic", default="/m2/step3/phase")
    parser.add_argument("--state", required=True)
    parser.add_argument("--timeout", required=True, type=float)
    arguments = parser.parse_args(rospy.myargv()[1:])
    if arguments.timeout <= 0.0:
        parser.error("timeout must be positive")

    # roslaunch's __name remap makes this the target Ground node name.  The
    # immutable script's subsequent init_node call is therefore idempotent.
    rospy.init_node("brick_pose_gate")
    condition = threading.Condition()
    observed = {"state": ""}

    def callback(message):
        with condition:
            observed["state"] = _state(message)
            condition.notify_all()

    subscriber = rospy.Subscriber(
        arguments.topic, String, callback, queue_size=10)
    deadline = time.monotonic() + arguments.timeout
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        with condition:
            phase = observed["state"]
        if phase == "FAILED" or phase.startswith("FAILED:"):
            rospy.logerr("M2 phase failed before Ground node start: %s", phase)
            return 4
        if (phase == arguments.state and
                rospy.Time.now().to_nsec() > 0):
            subscriber.unregister()
            # Keep sys.argv unchanged so repeated rospy.init_node sees the
            # identical initialization tuple.  The Ground node has no parser.
            runpy.run_path(arguments.script, run_name="__main__")
            return 0
        with condition:
            condition.wait(timeout=0.02)
    rospy.logerr("M2 phase/clock wait timed out for %s", arguments.state)
    return 3


if __name__ == "__main__":
    raise SystemExit(main())
