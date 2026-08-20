#!/usr/bin/env python3
"""Physical controller adapter for the frozen Ground handoff lifecycle."""

import json
import math
import threading
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import (FollowJointTrajectoryAction,
                              FollowJointTrajectoryGoal)
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


class ControllerResetHandoff:
    """Bridge frozen lifecycle names using only real trajectory controllers."""

    def __init__(self):
        self.controllers = list(rospy.get_param(
            "~controllers", ["arm_controller", "gripper_controller"]))
        self.joints = list(rospy.get_param("~joints", [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
            "left_outer_knuckle_joint",
        ]))
        self.timeout = float(rospy.get_param("~timeout", 15.0))
        self.velocity_tolerance = float(rospy.get_param(
            "~velocity_tolerance", 0.15))
        self.settle_duration = float(rospy.get_param(
            "~settle_duration", 0.50))
        self.recovery_joints = list(rospy.get_param(
            "~recovery_joints", self.joints[:6]))
        self.recovery_positions = [float(item) for item in rospy.get_param(
            "~recovery_positions", [0.0, -0.3, -0.6, 0.0, 1.5, 0.0])]
        self.recovery_duration = float(rospy.get_param(
            "~recovery_duration", 2.5))
        self.gripper_joint = rospy.get_param(
            "~gripper_joint", "left_outer_knuckle_joint")
        self.gripper_recovery_position = float(rospy.get_param(
            "~gripper_recovery_position", 0.0))
        self.gripper_lower = float(rospy.get_param(
            "~gripper_joint_lower", 0.0))
        self.gripper_upper = float(rospy.get_param(
            "~gripper_joint_upper", 0.93))
        self.gripper_limit_tolerance = float(rospy.get_param(
            "~gripper_limit_tolerance", 0.005))
        self.gripper_recovery_tolerance = float(rospy.get_param(
            "~gripper_recovery_tolerance", 0.005))
        if (not self.controllers or not self.joints or self.timeout <= 0.0 or
                self.velocity_tolerance <= 0.0 or
                self.settle_duration <= 0.0 or
                not self.recovery_joints or
                len(self.recovery_joints) != len(self.recovery_positions) or
                len(set(self.recovery_joints)) != len(self.recovery_joints) or
                not set(self.recovery_joints).issubset(set(self.joints)) or
                not all(math.isfinite(item)
                        for item in self.recovery_positions) or
                self.recovery_duration <= 0.0 or
                self.recovery_duration + self.settle_duration >= self.timeout or
                self.gripper_joint not in self.joints or
                not all(math.isfinite(item) for item in (
                    self.gripper_recovery_position, self.gripper_lower,
                    self.gripper_upper, self.gripper_limit_tolerance,
                    self.gripper_recovery_tolerance)) or
                self.gripper_lower >= self.gripper_upper or
                self.gripper_limit_tolerance < 0.0 or
                self.gripper_recovery_tolerance <= 0.0 or
                not self.gripper_lower <= self.gripper_recovery_position <=
                self.gripper_upper):
            raise rospy.ROSInitException("invalid controller handoff parameters")

        self.condition = threading.Condition(threading.RLock())
        self.plugin_state = ""
        self.busy = False
        self.release_ready = False
        self.joint_sample = None
        self.command_pub = rospy.Publisher(
            "/ground_pick/mobile_manipulation/command", String,
            queue_size=2, latch=False)
        self.status_pub = rospy.Publisher(
            "/baseline/handoff/status", String, queue_size=2, latch=True)
        self.audit_pub = rospy.Publisher(
            "/baseline/handoff/audit", String, queue_size=10, latch=True)
        rospy.Subscriber(
            "/baseline/handoff/request", String, self._request_cb,
            queue_size=2)
        rospy.Subscriber(
            "/ground_pick/mobile_manipulation/status", String,
            self._plugin_status_cb, queue_size=10)
        rospy.Subscriber(
            "/joint_states", JointState, self._joint_cb, queue_size=20)
        rospy.wait_for_service(
            "/controller_manager/list_controllers", timeout=self.timeout)
        self.list_controllers = rospy.ServiceProxy(
            "/controller_manager/list_controllers", ListControllers)
        self.arm_action = actionlib.SimpleActionClient(
            "/arm_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        self.gripper_action = actionlib.SimpleActionClient(
            "/gripper_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        self.status_pub.publish(String(data="WAITING"))

    def _publish_audit(self, state, reason="", **extra):
        payload = {
            "state": state,
            "reason": reason,
            "motion_interface":
                "FollowJointTrajectory recovery -> stability audit",
            "shortcut_write_interfaces": [],
            "wall_time": time.time(),
            "ros_time": rospy.Time.now().to_sec(),
        }
        payload.update(extra)
        self.audit_pub.publish(String(data=json.dumps(
            payload, sort_keys=True, allow_nan=False)))

    def _plugin_status_cb(self, message):
        with self.condition:
            self.plugin_state = message.data
            self.condition.notify_all()
        if message.data in ("FAILED", "STARTUP_ANCHORED",
                            "NAVIGATION_ACTIVE"):
            self.status_pub.publish(message)

    def _joint_cb(self, message):
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        if not all(name in positions and name in velocities
                   for name in self.joints):
            return
        values = [float(positions[name]) for name in self.joints]
        speeds = [float(velocities[name]) for name in self.joints]
        if not all(math.isfinite(item) for item in values + speeds):
            return
        with self.condition:
            self.joint_sample = (
                time.monotonic(), values, speeds, message.header.stamp.to_sec())
            self.condition.notify_all()

    def _request_cb(self, message):
        if message.data not in ("RELEASE", "ENABLE_GRAVITY"):
            self._fail("unsupported_command")
            return
        with self.condition:
            if self.busy:
                self._fail("handoff_busy")
                return
            self.busy = True
        threading.Thread(
            target=self._worker, args=(message.data,), daemon=True).start()

    def _controller_states(self):
        return {item.name: item.state
                for item in self.list_controllers().controller}

    def _wait_plugin(self, expected, deadline):
        with self.condition:
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                if self.plugin_state == expected:
                    return
                if self.plugin_state == "FAILED":
                    raise RuntimeError("plugin_failed")
                self.condition.wait(timeout=0.02)
        raise RuntimeError("plugin_{}_timeout".format(expected.lower()))

    def _wait_controllers_running(self, deadline):
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            states = self._controller_states()
            if all(states.get(name) == "running" for name in self.controllers):
                return
            time.sleep(0.02)
        raise RuntimeError("controller_running_timeout")

    def _wait_joints_stable(self, deadline):
        stable_since = None
        latest = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.condition:
                sample = self.joint_sample
            now = time.monotonic()
            if sample is None or now - sample[0] > 0.25:
                stable_since = None
                time.sleep(0.02)
                continue
            latest = sample
            maximum_velocity = max(abs(item) for item in sample[2])
            if maximum_velocity > self.velocity_tolerance:
                stable_since = None
            elif stable_since is None:
                stable_since = now
            elif now - stable_since >= self.settle_duration:
                rospy.loginfo(
                    "[BASELINE_HANDOFF] physical controllers stayed running; "
                    "max_joint_velocity=%.6f sample_stamp=%.6f",
                    maximum_velocity, sample[3])
                return {
                    "maximum_velocity": maximum_velocity,
                    "joint_positions": list(sample[1]),
                    "joint_velocities": list(sample[2]),
                    "sample_stamp": sample[3],
                    "stable_duration": now - stable_since,
                }
            time.sleep(0.02)
        if latest is None:
            raise RuntimeError("joint_stability_timeout:no_finite_sample")
        raise RuntimeError(
            "joint_stability_timeout:max_velocity={:.6f}:age={:.3f}".format(
                max(abs(item) for item in latest[2]),
                time.monotonic() - latest[0]))

    def _recovery_goal(self, joint_names, initial, target):
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.header.stamp = rospy.Time.now() + rospy.Duration(0.05)
        goal.trajectory.joint_names = list(joint_names)
        start = JointTrajectoryPoint()
        start.positions = list(initial)
        start.velocities = [0.0] * len(initial)
        start.time_from_start = rospy.Duration(0.10)
        finish = JointTrajectoryPoint()
        finish.positions = list(target)
        finish.velocities = [0.0] * len(target)
        finish.time_from_start = rospy.Duration(self.recovery_duration)
        goal.trajectory.points = [start, finish]
        return goal

    def _recover_travel_stow(self, deadline):
        """Continuously re-establish the travel pose after base anchoring.

        Gazebo's planar model transport can leave joint velocity transients
        even though joint coordinates remain controller-owned.  A real FJT
        goal damps those transients without writing Gazebo model/joint state.
        """
        remaining = deadline - time.monotonic()
        if remaining <= 0.0 or not self.arm_action.wait_for_server(
                rospy.Duration(min(remaining, 1.0))):
            raise RuntimeError("arm_recovery_action_unavailable")
        with self.condition:
            sample = self.joint_sample
        if sample is None or time.monotonic() - sample[0] > 0.25:
            raise RuntimeError("recovery_joint_sample_unavailable")
        current = dict(zip(self.joints, sample[1]))
        initial = [current[name] for name in self.recovery_joints]
        measured_gripper = current[self.gripper_joint]
        if not (self.gripper_lower - self.gripper_limit_tolerance <=
                measured_gripper <=
                self.gripper_upper + self.gripper_limit_tolerance):
            raise RuntimeError(
                "gripper_recovery_start_outside_real_limits:{:.6f}".format(
                    measured_gripper))
        initial_gripper = min(
            self.gripper_upper, max(self.gripper_lower, measured_gripper))
        gripper_recovery_required = (
            abs(measured_gripper - self.gripper_recovery_position) >
            self.gripper_recovery_tolerance)
        gripper_recovery_reason = (
            "GRIPPER_FJT_RECOVERY_REQUIRED" if gripper_recovery_required else
            "GRIPPER_ALREADY_AT_RECOVERY_TARGET")
        if gripper_recovery_required:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not self.gripper_action.wait_for_server(
                    rospy.Duration(min(remaining, 1.0))):
                raise RuntimeError("gripper_recovery_action_unavailable")
        arm_goal = self._recovery_goal(
            self.recovery_joints, initial, self.recovery_positions)
        gripper_goal = None
        if gripper_recovery_required:
            gripper_goal = self._recovery_goal(
                [self.gripper_joint], [initial_gripper],
                [self.gripper_recovery_position])
        self.status_pub.publish(String(data="RESTABILIZING"))
        self._publish_audit(
            "RESTABILIZING", "ANCHORED_BASE_FJT_RECOVERY",
            action_topic="/arm_controller/follow_joint_trajectory",
            gripper_action_topic=
                "/gripper_controller/follow_joint_trajectory",
            joint_names=list(self.recovery_joints),
            initial_positions=initial,
            target_positions=list(self.recovery_positions),
            gripper_joint=self.gripper_joint,
            measured_gripper_position=measured_gripper,
            commanded_initial_gripper_position=initial_gripper,
            gripper_target=self.gripper_recovery_position,
            gripper_recovery_required=gripper_recovery_required,
            gripper_recovery_reason=gripper_recovery_reason,
            gripper_recovery_tolerance=self.gripper_recovery_tolerance,
            planned_duration=self.recovery_duration,
            trajectory_point_count=2)
        # A gripper already at its verified recovery target must not consume
        # the frozen caller's bounded handoff window with a no-op trajectory.
        # Its velocity is still checked by the common post-FJT stable window.
        if gripper_recovery_required:
            self.gripper_action.send_goal(gripper_goal)
        self.arm_action.send_goal(arm_goal)
        remaining = deadline - time.monotonic()
        if remaining <= 0.0 or not self.arm_action.wait_for_result(
                rospy.Duration(remaining)):
            self.arm_action.cancel_goal()
            if gripper_recovery_required:
                self.gripper_action.cancel_goal()
            raise RuntimeError("arm_recovery_action_timeout")
        arm_state = self.arm_action.get_state()
        gripper_state = None
        if gripper_recovery_required:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not self.gripper_action.wait_for_result(
                    rospy.Duration(remaining)):
                self.gripper_action.cancel_goal()
                raise RuntimeError("gripper_recovery_action_timeout")
            gripper_state = self.gripper_action.get_state()
        if arm_state != GoalStatus.SUCCEEDED:
            raise RuntimeError(
                "arm_recovery_action_failed:state={}".format(arm_state))
        if (gripper_recovery_required and
                gripper_state != GoalStatus.SUCCEEDED):
            raise RuntimeError(
                "gripper_recovery_action_failed:state={}".format(
                    gripper_state))
        self._publish_audit(
            "RECOVERY_TRAJECTORY_COMPLETE", "FJT_SUCCEEDED",
            action_state=arm_state,
            gripper_action_state=gripper_state,
            action_topic="/arm_controller/follow_joint_trajectory",
            gripper_action_topic=
                "/gripper_controller/follow_joint_trajectory",
            joint_names=list(self.recovery_joints),
            initial_positions=initial,
            target_positions=list(self.recovery_positions),
            gripper_joint=self.gripper_joint,
            measured_gripper_position=measured_gripper,
            commanded_initial_gripper_position=initial_gripper,
            gripper_target=self.gripper_recovery_position,
            gripper_recovery_required=gripper_recovery_required,
            gripper_recovery_reason=gripper_recovery_reason,
            gripper_recovery_tolerance=self.gripper_recovery_tolerance,
            planned_duration=self.recovery_duration,
            trajectory_point_count=2)

    def _release(self, deadline):
        self._wait_controllers_running(deadline)
        # The planar plant is authoritative for the stopped-base condition.
        # Anchor that already-stopped base before asking the articulated
        # controller for a continuous stable window; while navigation still
        # owns the model pose, its Gazebo 11 handoff can legitimately produce
        # transient joint velocities even though the base command is zero.
        self.command_pub.publish(String(data="RELEASE"))
        self._wait_plugin("ANCHORED_RELEASED", deadline)
        self._wait_controllers_running(deadline)
        self._recover_travel_stow(deadline)
        stable_audit = self._wait_joints_stable(deadline)
        self.release_ready = True
        self.status_pub.publish(String(data="ANCHORED_RELEASED"))
        self._publish_audit(
            "ANCHORED_RELEASED", "FJT_RECOVERY_SETTLED",
            stability=stable_audit)

    def _activate(self, deadline):
        if not self.release_ready:
            raise RuntimeError("release_not_ready")
        self._wait_controllers_running(deadline)
        self.command_pub.publish(String(data="ENABLE_GRAVITY"))
        self._wait_plugin("ACTIVE_READY", deadline)
        self._wait_controllers_running(deadline)
        self._wait_joints_stable(deadline)
        self.status_pub.publish(String(data="ACTIVE_READY"))

    def _worker(self, command):
        try:
            deadline = time.monotonic() + self.timeout
            if command == "RELEASE":
                self._release(deadline)
            else:
                self._activate(deadline)
        except (RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
            self._fail(str(error))
        finally:
            with self.condition:
                self.busy = False

    def _fail(self, reason):
        rospy.logerr("[BASELINE_HANDOFF] FAILED: %s", reason)
        self.status_pub.publish(String(data="FAILED"))
        self._publish_audit("FAILED", reason)


if __name__ == "__main__":
    rospy.init_node("baseline_controller_handoff")
    ControllerResetHandoff()
    rospy.spin()
