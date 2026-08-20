#!/usr/bin/env python3
"""Delay a frozen discovery executable until Gazebo control is usable."""

import os
import sys
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import (FollowJointTrajectoryAction,
                              FollowJointTrajectoryGoal)
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from ground_aerial_benchmark.startup_gate import (ordered_joint_positions,
                                                  required_controllers_running,
                                                  valid_joint_sample)


SERVICE = "/controller_manager/list_controllers"
JOINT_TOPIC = "/joint_states"
# The unchanged discovery node owns the real five-second ready trajectory and
# its stable-arrival check.  This wrapper only bounds infrastructure startup.
TIMEOUT = 25.0
ARM_JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)
BOOTSTRAP_READY_POSITIONS = (
    0.2040, -0.9584, 1.7778, 1.1465, 1.5710, 0.2038,
)
BOOTSTRAP_DURATION = 7.0
BOOTSTRAP_ACTION = "/arm_controller/follow_joint_trajectory"


def _controller_states(response):
    return {item.name: item.state for item in response.controller}


def wait_until_ready():
    deadline = time.monotonic() + TIMEOUT
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if rospy.Time.now().to_sec() <= 0.0:
            time.sleep(0.05)
            continue
        try:
            rospy.wait_for_service(SERVICE, timeout=0.5)
            response = rospy.ServiceProxy(SERVICE, ListControllers)()
            if not required_controllers_running(_controller_states(response)):
                time.sleep(0.05)
                continue
            remaining = max(0.05, deadline - time.monotonic())
            message = rospy.wait_for_message(
                JOINT_TOPIC, JointState, timeout=min(1.0, remaining))
            if valid_joint_sample(
                    ARM_JOINTS, message.name,
                    message.position, message.velocity):
                return message
        except (rospy.ROSException, rospy.ServiceException):
            time.sleep(0.05)
    return None


def bootstrap_ready_trajectory(sample):
    """Use ros_control once to remove Gazebo spawn-state nondeterminism."""
    try:
        current = ordered_joint_positions(
            ARM_JOINTS, sample.name, sample.position, sample.velocity)
        client = actionlib.SimpleActionClient(
            BOOTSTRAP_ACTION, FollowJointTrajectoryAction)
        if not client.wait_for_server(rospy.Duration(10.0)):
            return False
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.header.stamp = rospy.Time.now() + rospy.Duration(0.2)
        goal.trajectory.joint_names = list(ARM_JOINTS)
        start = JointTrajectoryPoint()
        start.positions = list(current)
        start.velocities = [0.0] * len(ARM_JOINTS)
        start.time_from_start = rospy.Duration(0.5)
        target = JointTrajectoryPoint()
        target.positions = list(BOOTSTRAP_READY_POSITIONS)
        target.velocities = [0.0] * len(ARM_JOINTS)
        target.time_from_start = rospy.Duration(BOOTSTRAP_DURATION)
        goal.trajectory.points = [start, target]
        client.send_goal(goal)
        if not client.wait_for_result(rospy.Duration(BOOTSTRAP_DURATION + 5.0)):
            client.cancel_goal()
            return False
        return client.get_state() == GoalStatus.SUCCEEDED
    except (rospy.ROSException, ValueError):
        return False


def main():
    target = sys.argv[1:]
    if not target:
        print("ground discovery runtime gate needs an executable",
              file=sys.stderr)
        return 2
    rospy.init_node(
        "m3_ground_discovery_runtime_gate", argv=[sys.argv[0]],
        anonymous=True, disable_signals=True)
    sample = wait_until_ready()
    if sample is None:
        rospy.logerr("[M3_STARTUP_GATE] Gazebo/controller readiness timeout")
        return 2
    if not bootstrap_ready_trajectory(sample):
        rospy.logerr("[M3_STARTUP_GATE] bootstrap ready trajectory failed")
        return 3
    rospy.loginfo(
        "[M3_STARTUP_GATE] nonzero clock, running controllers and a finite "
        "six-joint state confirmed; bootstrap ready trajectory succeeded; "
        "executing frozen ready trajectory")
    rospy.signal_shutdown("handoff to frozen discovery")
    time.sleep(0.10)
    os.execv(target[0], target)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
