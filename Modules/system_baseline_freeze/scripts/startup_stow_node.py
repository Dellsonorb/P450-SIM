#!/usr/bin/env python3
"""Move AUBO from Gazebo spawn state to a collision-checked safe stow."""
import json
import math
import threading
import time
import copy

import actionlib
import moveit_commander
import rospy
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import (FollowJointTrajectoryAction,
                              FollowJointTrajectoryGoal)
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import (AllowedCollisionEntry, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import (ApplyPlanningScene, GetPlanningScene,
                             GetPlanningSceneRequest)
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from system_baseline_freeze.startup_stow import (
    JointSettleWindow, bounded_motion_duration,
    merge_allowed_collision_pairs, validate_gripper_preopen_start,
    validate_planned_trajectory)


class StartupStowNode:
    def __init__(self):
        self.joint_names = list(rospy.get_param("~joint_names"))
        self.target = [float(value) for value in
                       rospy.get_param("~target_positions")]
        self.planning_time = float(rospy.get_param("~planning_time", 8.0))
        self.planning_attempts = int(rospy.get_param(
            "~planning_attempts", 8))
        self.velocity_scaling = float(rospy.get_param(
            "~velocity_scaling", 0.15))
        self.acceleration_scaling = float(rospy.get_param(
            "~acceleration_scaling", 0.15))
        self.endpoint_tolerance = float(rospy.get_param(
            "~endpoint_tolerance", 0.01))
        self.position_tolerance = float(rospy.get_param(
            "~position_tolerance", 0.02))
        self.velocity_tolerance = float(rospy.get_param(
            "~velocity_tolerance", 0.03))
        self.stable_duration = float(rospy.get_param(
            "~stable_duration", 0.75))
        self.post_action_settle_timeout = float(rospy.get_param(
            "~post_action_settle_timeout", 10.0))
        self.max_sample_age = float(rospy.get_param(
            "~max_sample_age", 0.25))
        self.startup_timeout = float(rospy.get_param(
            "~startup_timeout", 35.0))
        self.trajectory_margin = float(rospy.get_param(
            "~trajectory_timeout_margin", 6.0))
        self.gripper_joint = rospy.get_param(
            "~gripper_joint", "left_outer_knuckle_joint")
        self.gripper_target = float(rospy.get_param(
            "~gripper_target", 0.0))
        self.gripper_speed = float(rospy.get_param(
            "~gripper_speed", 0.8))
        self.gripper_min_duration = float(rospy.get_param(
            "~gripper_min_duration", 2.0))
        self.gripper_max_duration = float(rospy.get_param(
            "~gripper_max_duration", 40.0))
        self.gripper_position_tolerance = float(rospy.get_param(
            "~gripper_position_tolerance", 0.08))
        self.gripper_velocity_tolerance = float(rospy.get_param(
            "~gripper_velocity_tolerance", 0.05))
        self.gripper_joint_lower = float(rospy.get_param(
            "~gripper_joint_lower", 0.0))
        self.gripper_joint_upper = float(rospy.get_param(
            "~gripper_joint_upper", 0.93))
        self.gripper_limit_tolerance = float(rospy.get_param(
            "~gripper_limit_tolerance", 0.005))
        self.reference_frame = rospy.get_param(
            "~reference_frame", "base_link")
        self.task_brick_pose_topic = rospy.get_param(
            "~task_brick_pose_topic", "/ground_pick/refined_brick_pose")
        self.task_pose_max_age = float(rospy.get_param(
            "~task_pose_max_age", 1.0))
        self.brick_dimensions = tuple(float(value) for value in
                                      rospy.get_param(
                                          "~brick_dimensions",
                                          [0.240, 0.053, 0.115]))
        self.travel_stow_projection = rospy.get_param(
            "~travel_stow_projection", "UNVERIFIED")
        self.status_topic = rospy.get_param(
            "~status_topic", "/baseline/startup_stow/status")
        self._validate_parameters()

        self.lock = threading.Condition(threading.RLock())
        self.latest_joint = None
        self.settle = JointSettleWindow(
            self.joint_names, self.target, self.position_tolerance,
            self.velocity_tolerance, self.stable_duration,
            self.max_sample_age)
        self.gripper_settle = JointSettleWindow(
            [self.gripper_joint], [self.gripper_target],
            self.gripper_position_tolerance,
            self.gripper_velocity_tolerance, self.stable_duration,
            self.max_sample_age)
        self.settled = False
        self.gripper_settled = False
        self.started = time.monotonic()
        self.audit = {
            "state": "WAITING",
            "reason": "WAITING_FOR_MOVEIT_AND_CONTROLLER",
            "joint_names": list(self.joint_names),
            "target_positions": list(self.target),
            "travel_stow_projection": self.travel_stow_projection,
            "post_action_settle_timeout": self.post_action_settle_timeout,
            "motion_interface": "MoveIt plan -> FollowJointTrajectory",
            "action_topic": "/arm_controller/follow_joint_trajectory",
            "gripper_action_topic":
                "/gripper_controller/follow_joint_trajectory",
            "planning_group": "manipulator",
            "collision_guards": [],
            "shortcut_write_interfaces": [],
        }
        self.publisher = rospy.Publisher(
            self.status_topic, String, queue_size=2, latch=True)
        self.joint_subscriber = rospy.Subscriber(
            "/joint_states", JointState, self._joint_cb, queue_size=30)
        self.latest_task_brick_pose = None
        self.task_pose_subscriber = rospy.Subscriber(
            self.task_brick_pose_topic, PoseStamped,
            self._task_pose_cb, queue_size=1)
        self.action = actionlib.SimpleActionClient(
            "/arm_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        self.gripper_action = actionlib.SimpleActionClient(
            "/gripper_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        self.group = None
        self.scene = None
        self.compatibility_allowed_pairs = (
            ("left_finger_pad", "right_finger"),
            ("right_finger_pad", "left_finger"),
            ("right_finger_pad", "left_outer_knuckle"),
            ("left_finger_pad", "right_outer_knuckle"),
        )
        self._publish()

    def _validate_parameters(self):
        numbers = (self.target + list(self.brick_dimensions) + [
            self.planning_time, self.velocity_scaling,
            self.acceleration_scaling, self.endpoint_tolerance,
            self.position_tolerance, self.velocity_tolerance,
            self.stable_duration, self.max_sample_age, self.startup_timeout,
            self.post_action_settle_timeout, self.trajectory_margin,
            self.gripper_target,
            self.gripper_speed, self.gripper_min_duration,
            self.gripper_max_duration, self.gripper_position_tolerance,
            self.gripper_velocity_tolerance,
            self.gripper_joint_lower, self.gripper_joint_upper,
            self.gripper_limit_tolerance, self.task_pose_max_age])
        if (len(self.joint_names) != 6 or len(set(self.joint_names)) != 6 or
                len(self.target) != 6 or len(self.brick_dimensions) != 3 or
                not all(math.isfinite(value) for value in numbers) or
                any(value <= 0.0 for value in self.brick_dimensions) or
                self.planning_time <= 0.0 or self.planning_attempts <= 0 or
                not 0.0 < self.velocity_scaling <= 1.0 or
                not 0.0 < self.acceleration_scaling <= 1.0 or
                min(self.endpoint_tolerance, self.position_tolerance,
                    self.velocity_tolerance, self.stable_duration,
                    self.max_sample_age, self.startup_timeout,
                    self.post_action_settle_timeout,
                    self.trajectory_margin, self.gripper_speed,
                    self.gripper_min_duration, self.gripper_max_duration,
                    self.gripper_position_tolerance,
                    self.gripper_velocity_tolerance) <= 0.0 or
                self.task_pose_max_age <= 0.0 or
                self.gripper_min_duration > self.gripper_max_duration or
                self.gripper_joint_lower >= self.gripper_joint_upper or
                self.gripper_limit_tolerance < 0.0 or
                self.travel_stow_projection != "CHASSIS_CONTAINED" or
                not self.gripper_joint):
            raise rospy.ROSInitException("invalid startup stow parameters")

    def _publish(self, state=None, reason=None, **fields):
        if state is not None:
            self.audit["state"] = state
        if reason is not None:
            self.audit["reason"] = reason
        self.audit.update(fields)
        self.audit["ros_time"] = rospy.Time.now().to_sec()
        self.audit["wall_elapsed"] = time.monotonic() - self.started
        payload = json.dumps(self.audit, sort_keys=True)
        self.publisher.publish(String(data=payload))
        rospy.loginfo("[BASELINE_STARTUP_STOW] %s", payload)

    def _joint_cb(self, message):
        stamp = message.header.stamp.to_sec()
        now = rospy.Time.now().to_sec()
        with self.lock:
            self.latest_joint = message
            self.settled = self.settle.observe(
                now, stamp, message.name, message.position, message.velocity)
            self.gripper_settled = self.gripper_settle.observe(
                now, stamp, message.name, message.position, message.velocity)
            self.lock.notify_all()

    def _task_pose_cb(self, message):
        with self.lock:
            self.latest_task_brick_pose = copy.deepcopy(message)

    def _wait_joint_sample(self, deadline):
        with self.lock:
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                message = self.latest_joint
                if message is not None:
                    positions = dict(zip(message.name, message.position))
                    velocities = dict(zip(message.name, message.velocity))
                    required = self.joint_names + [self.gripper_joint]
                    if all(name in positions and name in velocities
                           for name in required):
                        values = [float(positions[name])
                                  for name in self.joint_names]
                        speeds = [float(velocities[name])
                                  for name in self.joint_names]
                        gripper_position = float(positions[
                            self.gripper_joint])
                        gripper_velocity = float(velocities[
                            self.gripper_joint])
                        age = (rospy.Time.now() -
                               message.header.stamp).to_sec()
                        if (all(math.isfinite(value)
                                for value in values + speeds + [
                                    gripper_position, gripper_velocity]) and
                                0.0 <= age <= self.max_sample_age):
                            return values, gripper_position
                self.lock.wait(timeout=0.05)
        raise RuntimeError("JOINT_SAMPLE_TIMEOUT")

    def _wait_settled(self, deadline):
        with self.lock:
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                if self.settled:
                    return {
                        "max_error": self.settle.max_error,
                        "max_velocity": self.settle.max_velocity,
                        "stable_duration": self.settle.stable_elapsed,
                        "sample_count": self.settle.sample_count,
                    }
                self.lock.wait(timeout=0.05)
        raise RuntimeError("STOW_SETTLE_TIMEOUT")

    def _settle_diagnostic(self):
        with self.lock:
            return {
                "max_error": self.settle.max_error,
                "max_velocity": self.settle.max_velocity,
                "stable_duration": self.settle.stable_elapsed,
                "required_stable_duration": self.stable_duration,
                "sample_count": self.settle.sample_count,
                "position_tolerance": self.position_tolerance,
                "velocity_tolerance": self.velocity_tolerance,
                "last_error_by_joint": self.settle.last_error_by_joint,
                "last_velocity_by_joint": self.settle.last_velocity_by_joint,
                "peak_error_by_joint": self.settle.peak_error_by_joint,
                "peak_velocity_by_joint": self.settle.peak_velocity_by_joint,
                "last_rejection_reason": self.settle.last_rejection_reason,
                "last_rejection_joint": self.settle.last_rejection_joint,
                "rejection_counts": self.settle.rejection_counts,
                "rejection_counts_by_joint":
                    self.settle.rejection_counts_by_joint,
            }

    def _wait_gripper_settled(self, deadline):
        with self.lock:
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                if self.gripper_settled:
                    return {
                        "max_error": self.gripper_settle.max_error,
                        "max_velocity": self.gripper_settle.max_velocity,
                        "stable_duration": self.gripper_settle.stable_elapsed,
                        "sample_count": self.gripper_settle.sample_count,
                    }
                self.lock.wait(timeout=0.05)
        raise RuntimeError("GRIPPER_PREOPEN_SETTLE_TIMEOUT")

    def _preopen_gripper(self, initial_position, start_audit, deadline):
        duration = bounded_motion_duration(
            initial_position, self.gripper_target, self.gripper_speed,
            self.gripper_min_duration, self.gripper_max_duration)
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.joint_names = [self.gripper_joint]
        start_lead = 0.20
        start = JointTrajectoryPoint()
        start.positions = [initial_position]
        start.velocities = [0.0]
        start.time_from_start = rospy.Duration(start_lead)
        target = JointTrajectoryPoint()
        target.positions = [self.gripper_target]
        target.velocities = [0.0]
        target.time_from_start = rospy.Duration(start_lead + duration)
        goal.trajectory.points = [start, target]
        goal.trajectory.header.stamp = (
            rospy.Time.now() + rospy.Duration(0.20))
        goal.goal_time_tolerance = rospy.Duration(2.0)
        with self.lock:
            self.gripper_settle.reset()
            self.gripper_settled = False
        self._publish(
            "PREOPENING", "GRIPPER_FJT_PREOPEN",
            gripper_preopen={
                "state": "MOVING",
                "initial_position": initial_position,
                "target": self.gripper_target,
                "planned_duration": duration,
                "max_speed": self.gripper_speed,
                "controller_start": start_audit,
                "trajectory_point_count": len(goal.trajectory.points),
            })
        self.gripper_action.send_goal(goal)
        available = max(0.1, deadline - time.monotonic())
        if not self.gripper_action.wait_for_result(rospy.Duration(min(
                start_lead + duration + self.trajectory_margin, available))):
            self.gripper_action.cancel_goal()
            raise RuntimeError("GRIPPER_PREOPEN_EXECUTION_TIMEOUT")
        action_state = self.gripper_action.get_state()
        if action_state != GoalStatus.SUCCEEDED:
            result = self.gripper_action.get_result()
            raise RuntimeError(
                "GRIPPER_PREOPEN_EXECUTION_FAILED:{}:{}:{}".format(
                    action_state, getattr(result, "error_code", None),
                    getattr(result, "error_string", "")))
        settle_audit = self._wait_gripper_settled(min(
            deadline, time.monotonic() + self.stable_duration + 3.0))
        self.audit["gripper_preopen"] = {
            "state": "VERIFIED",
            "initial_position": initial_position,
            "target": self.gripper_target,
            "planned_duration": duration,
            "max_speed": self.gripper_speed,
            "controller_start": start_audit,
            "trajectory_point_count": len(goal.trajectory.points),
            "action_state": action_state,
            "arrival": settle_audit,
        }
        self._publish("PREOPENED", "GRIPPER_FJT_PREOPEN_VERIFIED")

    def _add_collision_guards(self, deadline):
        ground = PoseStamped()
        ground.header.frame_id = "aubo_i5_base_link"
        ground.header.stamp = rospy.Time.now()
        ground.pose.orientation.w = 1.0
        ground.pose.position.x = 2.0
        ground.pose.position.z = -0.532
        self.scene.add_box(
            "baseline_startup_ground_guard", ground,
            size=(3.2, 4.0, 0.10))
        required = {"baseline_startup_ground_guard"}
        with self.lock:
            brick = copy.deepcopy(self.latest_task_brick_pose)
        if brick is not None:
            age = (rospy.Time.now() - brick.header.stamp).to_sec()
            values = (
                brick.pose.position.x, brick.pose.position.y,
                brick.pose.position.z, brick.pose.orientation.x,
                brick.pose.orientation.y, brick.pose.orientation.z,
                brick.pose.orientation.w,
            )
            if (brick.header.frame_id != self.reference_frame or
                    not 0.0 <= age <= self.task_pose_max_age or
                    not all(math.isfinite(value) for value in values)):
                raise RuntimeError("TASK_POSE_BRICK_GUARD_INVALID")
            brick.header.stamp = rospy.Time.now()
            self.scene.add_box(
                "baseline_startup_brick_guard", brick,
                size=self.brick_dimensions)
            required.add("baseline_startup_brick_guard")
            self.audit["brick_guard_source"] = "TASK_POSE"
            self.audit["brick_guard_pose"] = [
                brick.pose.position.x, brick.pose.position.y,
                brick.pose.position.z]
        else:
            # The bootstrap stow is chassis-contained. Never substitute
            # scenario or Gazebo target truth for a missing task pose.
            self.audit["brick_guard_source"] = "TASK_POSE_UNAVAILABLE"
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if required.issubset(set(self.scene.get_known_object_names())):
                self.audit["collision_guards"] = sorted(required)
                return
            rospy.rostime.wallsleep(0.05)
        raise RuntimeError("PLANNING_SCENE_GUARD_TIMEOUT")

    def _apply_compatibility_acm(self, deadline):
        service_timeout = max(0.1, deadline - time.monotonic())
        rospy.wait_for_service("/get_planning_scene", timeout=service_timeout)
        rospy.wait_for_service(
            "/apply_planning_scene",
            timeout=max(0.1, deadline - time.monotonic()))
        get_scene = rospy.ServiceProxy(
            "/get_planning_scene", GetPlanningScene)
        apply_scene = rospy.ServiceProxy(
            "/apply_planning_scene", ApplyPlanningScene)
        request = GetPlanningSceneRequest()
        request.components.components = \
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        current = get_scene(request).scene.allowed_collision_matrix
        names, values, changed = merge_allowed_collision_pairs(
            current.entry_names,
            [entry.enabled for entry in current.entry_values],
            self.compatibility_allowed_pairs)
        updated = copy.deepcopy(current)
        updated.entry_names = names
        updated.entry_values = [AllowedCollisionEntry(enabled=row)
                                for row in values]
        message = PlanningScene()
        message.is_diff = True
        message.allowed_collision_matrix = updated
        if not apply_scene(message).success:
            raise RuntimeError("AG95_COMPATIBILITY_ACM_APPLY_FAILED")

        verify = get_scene(request).scene.allowed_collision_matrix
        verify_names = list(verify.entry_names)
        verify_values = [list(entry.enabled)
                         for entry in verify.entry_values]
        for left, right in self.compatibility_allowed_pairs:
            if (left not in verify_names or right not in verify_names or
                    not verify_values[verify_names.index(left)][
                        verify_names.index(right)]):
                raise RuntimeError("AG95_COMPATIBILITY_ACM_VERIFY_FAILED")
        self.audit["compatibility_allowed_pairs"] = [
            [left, right] for left, right in self.compatibility_allowed_pairs]
        self.audit["compatibility_acm_new_pair_count"] = changed

    def _remove_collision_guards(self):
        if self.scene is None:
            return
        for name in ("baseline_startup_brick_guard",
                     "baseline_startup_ground_guard"):
            self.scene.remove_world_object(name)

    def run(self):
        deadline = time.monotonic() + self.startup_timeout
        try:
            initial_positions, initial_gripper = self._wait_joint_sample(
                deadline)
            if not self.action.wait_for_server(rospy.Duration(
                    max(0.1, deadline - time.monotonic()))):
                raise RuntimeError("FJT_SERVER_TIMEOUT")
            if not self.gripper_action.wait_for_server(rospy.Duration(
                    max(0.1, deadline - time.monotonic()))):
                raise RuntimeError("GRIPPER_FJT_SERVER_TIMEOUT")
            gripper_start_audit = validate_gripper_preopen_start(
                initial_gripper, self.gripper_joint_lower,
                self.gripper_joint_upper, self.gripper_target,
                self.gripper_limit_tolerance)
            self._preopen_gripper(
                gripper_start_audit["command_initial_position"],
                gripper_start_audit, deadline)
            self.scene = moveit_commander.PlanningSceneInterface(
                synchronous=True)
            self.group = moveit_commander.MoveGroupCommander(
                "manipulator", wait_for_servers=max(
                    0.1, deadline - time.monotonic()))
            self.group.set_planning_time(self.planning_time)
            self.group.set_num_planning_attempts(self.planning_attempts)
            self.group.set_max_velocity_scaling_factor(self.velocity_scaling)
            self.group.set_max_acceleration_scaling_factor(
                self.acceleration_scaling)
            self._apply_compatibility_acm(deadline)
            self._add_collision_guards(deadline)
            self.group.set_start_state_to_current_state()
            self.group.set_joint_value_target(dict(zip(
                self.joint_names, self.target)))
            plan = self.group.plan()
            trajectory, reason, planned_duration = \
                validate_planned_trajectory(
                    plan, self.joint_names, self.target,
                    self.endpoint_tolerance)
            if trajectory is None:
                raise RuntimeError(reason)

            goal = FollowJointTrajectoryGoal()
            goal.trajectory = trajectory
            goal.trajectory.header.stamp = (
                rospy.Time.now() + rospy.Duration(0.20))
            goal.goal_time_tolerance = rospy.Duration(2.0)
            with self.lock:
                self.settle.reset()
                self.settled = False
            self._publish(
                "MOVING", "MOVEIT_PLAN_ACCEPTED",
                initial_positions=initial_positions,
                planned_duration=planned_duration,
                trajectory_point_count=len(trajectory.points))
            self.action.send_goal(goal)
            if not self.action.wait_for_result(rospy.Duration(
                    planned_duration + self.trajectory_margin)):
                self.action.cancel_goal()
                raise RuntimeError("FJT_EXECUTION_TIMEOUT")
            action_state = self.action.get_state()
            if action_state != GoalStatus.SUCCEEDED:
                result = self.action.get_result()
                raise RuntimeError(
                    "FJT_EXECUTION_FAILED:{}:{}:{}".format(
                        action_state, getattr(result, "error_code", None),
                        getattr(result, "error_string", "")))
            # The arrival audit is about post-controller settling, not the
            # intended joint motion that preceded the successful action.
            with self.lock:
                self.settle.reset()
                self.settled = False
            settle_audit = self._wait_settled(
                min(deadline,
                    time.monotonic() + self.post_action_settle_timeout))
            self.group.stop()
            self._remove_collision_guards()
            self._publish(
                "READY", "MOVEIT_FJT_STOW_SETTLED",
                action_state=action_state,
                arrival=settle_audit,
                planning_scene_guards_removed=True)
            return True
        except Exception as error:
            self.action.cancel_goal()
            self.gripper_action.cancel_goal()
            if self.group is not None:
                self.group.stop()
            self._remove_collision_guards()
            self._publish("FAILED", str(error),
                          settle_diagnostic=self._settle_diagnostic())
            return False


def main():
    moveit_commander.roscpp_initialize([])
    rospy.init_node("baseline_startup_stow")
    node = StartupStowNode()
    if not node.run():
        rospy.signal_shutdown("startup stow failed")
        return 2
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
