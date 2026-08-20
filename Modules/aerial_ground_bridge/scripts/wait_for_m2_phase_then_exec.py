#!/usr/bin/env python3
"""Exec a frozen Ground node only after the audited M2 phase is latched."""

import argparse
import json
import os
import sys
import threading
import time

import rospy
from controller_manager_msgs.srv import ListControllers
from std_msgs.msg import String


CONTROLLER_SERVICE = "/controller_manager/list_controllers"


def _state(message):
    try:
        document = json.loads(message.data)
    except (TypeError, ValueError):
        return message.data
    return document.get("state", "") if isinstance(document, dict) else ""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/m2/step3/phase")
    parser.add_argument("--state", required=True)
    parser.add_argument("--timeout", required=True, type=float)
    parser.add_argument("--controller", default="")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    arguments = parser.parse_args()
    command = list(arguments.command)
    if command and command[0] == "--":
        command.pop(0)
    if arguments.timeout <= 0.0 or not command:
        parser.error("positive timeout and command after -- are required")

    rospy.init_node(
        "m2_step3_phase_wait", anonymous=True,
        disable_signals=True, argv=[sys.argv[0]])
    condition = threading.Condition()
    observed = {"state": ""}

    def callback(message):
        with condition:
            observed["state"] = _state(message)
            condition.notify_all()

    subscriber = rospy.Subscriber(
        arguments.topic, String, callback, queue_size=10)
    deadline = time.monotonic() + arguments.timeout
    proxy = rospy.ServiceProxy(CONTROLLER_SERVICE, ListControllers)
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        with condition:
            state = observed["state"]
        if state == arguments.state:
            if arguments.controller:
                try:
                    response = proxy()
                    if not any(item.name == arguments.controller and
                               item.state == "running"
                               for item in response.controller):
                        time.sleep(0.05)
                        continue
                except rospy.ServiceException:
                    time.sleep(0.05)
                    continue
            subscriber.unregister()
            rospy.signal_shutdown("audited phase reached")
            time.sleep(0.1)
            os.execvp(command[0], command)
        if state == "FAILED" or state.startswith("FAILED:"):
            print("M2_PHASE_FAILED_BEFORE_EXEC: {}".format(state),
                  file=sys.stderr)
            return 4
        with condition:
            condition.wait(timeout=0.05)
    print("M2_PHASE_WAIT_TIMEOUT: {} not observed on {}".format(
        arguments.state, arguments.topic), file=sys.stderr)
    return 3


if __name__ == "__main__":
    raise SystemExit(main())
