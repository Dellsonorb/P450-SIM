#!/usr/bin/env python3
"""Exec a frozen node only after one ros_control controller is RUNNING."""

import argparse
import os
import sys
import time

import rospy
from controller_manager_msgs.srv import ListControllers


SERVICE = "/controller_manager/list_controllers"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controller", required=True)
    parser.add_argument("--timeout", required=True, type=float)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    arguments = parser.parse_args()
    command = list(arguments.command)
    if command and command[0] == "--":
        command.pop(0)
    if arguments.timeout <= 0.0 or not command:
        parser.error("positive timeout and command after -- are required")

    rospy.init_node(
        "m2_step3a_controller_wait", anonymous=True,
        disable_signals=True, argv=[sys.argv[0]])
    deadline = time.monotonic() + arguments.timeout
    proxy = rospy.ServiceProxy(SERVICE, ListControllers)
    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()
        try:
            rospy.wait_for_service(SERVICE, timeout=min(remaining, 1.0))
            response = proxy()
            if any(item.name == arguments.controller and
                   item.state == "running" for item in response.controller):
                rospy.loginfo(
                    "controller %s is RUNNING; executing frozen node",
                    arguments.controller)
                rospy.signal_shutdown("controller ready")
                time.sleep(0.1)
                os.execvp(command[0], command)
        except (rospy.ROSException, rospy.ServiceException):
            pass
        time.sleep(0.05)
    print("CONTROLLER_WAIT_TIMEOUT: {} did not reach RUNNING".format(
        arguments.controller), file=sys.stderr)
    return 3


if __name__ == "__main__":
    raise SystemExit(main())
