#!/usr/bin/env python3
"""Run the validated Step 3A controller handoff before releasing Pick."""

import copy
import json
import threading
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import (FollowJointTrajectoryAction,
                              FollowJointTrajectoryGoal)
from controller_manager_msgs.srv import (SwitchController,
                                         SwitchControllerRequest)
from gazebo_msgs.srv import SetModelConfiguration
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from aerial_ground_bridge.gripper_stability import GripperStabilityWindow
from ground_aerial_benchmark.controller_stability import ControllerStabilityGate


class ControllerStablePoseRelay:
    """Qualify the Gazebo 11 fixed-model handoff, then publish once."""

    def __init__(self):
        self.joint_names = list(rospy.get_param("~joint_names"))
        self.positions = list(rospy.get_param("~positions"))
        self.timeout = float(rospy.get_param("~timeout", 30.0))
        self.duration = float(rospy.get_param("~duration", 5.0))
        self.position_tolerance = float(rospy.get_param(
            "~position_tolerance", 0.08))
        self.velocity_tolerance = float(rospy.get_param(
            "~velocity_tolerance", 0.05))
        self.stable_duration = float(rospy.get_param(
            "~stable_duration", 0.5))
        self.gripper_joint = rospy.get_param(
            "~gripper_joint_name", "left_outer_knuckle_joint")
        self.gripper_target = float(rospy.get_param(
            "~gripper_open_position", 0.0))
        self.gripper_motion_time = float(rospy.get_param(
            "~gripper_motion_time", 2.0))
        self.gripper_position_tolerance = float(rospy.get_param(
            "~gripper_position_tolerance", 0.05))
        self.gripper_velocity_tolerance = float(rospy.get_param(
            "~gripper_velocity_tolerance", 0.10))
        self.gripper_settle_duration = float(rospy.get_param(
            "~gripper_settle_duration", 0.8))
        self.robot_model = rospy.get_param("~robot_model", "bunker_aubo")
        self.model_description = rospy.get_param(
            "~model_description", "ground_pick_manipulation_description")
        if (len(self.joint_names) != 6 or len(self.positions) != 6 or
                self.timeout <= self.duration or self.duration <= 0.0):
            raise ValueError("valid AUBO observation handoff parameters required")

        self.lock = threading.RLock()
        self.started = False
        self.forwarded = False
        self.arm_client = None
        self.gripper_client = None
        self.last_state = None
        self.output = rospy.Publisher(
            rospy.get_param("~output_topic", "/brick_pose"),
            PoseStamped, queue_size=1, latch=True)
        self.status = rospy.Publisher(
            rospy.get_param("~status_topic",
                            "/m3/controller_stable_pose_relay/status"),
            String, queue_size=10, latch=True)
        rospy.Subscriber(
            rospy.get_param("~input_topic", "/m3/pre_stable_brick_pose"),
            PoseStamped, self.pose_callback, queue_size=1)
        rospy.on_shutdown(self.shutdown)
        self.publish_status("WAITING_POSE")

    def publish_status(self, state, reason="", **fields):
        payload = {
            "state": state, "reason": reason,
            "stamp": rospy.Time.now().to_sec(),
        }
        payload.update(fields)
        self.status.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[M3_CONTROLLER_HANDOFF] %s",
                      json.dumps(payload, sort_keys=True))
        self.last_state = state

    def pose_callback(self, message):
        with self.lock:
            if self.started or self.forwarded:
                self.publish_status("DUPLICATE_IGNORED")
                return
            self.started = True
        self.publish_status("ARMED")
        worker = threading.Thread(
            target=self._handoff, args=(copy.deepcopy(message),),
            name="m3_controller_handoff")
        worker.daemon = True
        worker.start()

    @staticmethod
    def _remaining(deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            raise RuntimeError("HANDOFF_TIMEOUT")
        return remaining

    def _execute_observation_trajectory(self, deadline):
        if self.arm_client is None:
            raise RuntimeError("ARM_ACTION_UNAVAILABLE")
        self.publish_status("EXECUTE_OBSERVATION_TRAJECTORY")
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = self.positions
        point.time_from_start = rospy.Duration(self.duration)
        goal.trajectory.points = [point]
        goal.trajectory.header.stamp = rospy.Time.now() + rospy.Duration(0.2)
        self.arm_client.send_goal(goal)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.arm_client.wait_for_result(rospy.Duration(0.2)):
                if self.arm_client.get_state() != GoalStatus.SUCCEEDED:
                    raise RuntimeError(
                        "OBSERVATION_TRAJECTORY_FAILED:{}".format(
                            self.arm_client.get_state()))
                return
            rospy.rostime.wallsleep(0.05)
        self.arm_client.cancel_goal()
        raise RuntimeError("OBSERVATION_TRAJECTORY_TIMEOUT")

    def _wait_arm_action_wall(self, deadline):
        """Wait through ros_control action re-registration using wall time."""
        self.publish_status("WAIT_ARM_ACTION_SERVER")
        self.arm_client = actionlib.SimpleActionClient(
            "/arm_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.arm_client.wait_for_server(rospy.Duration(0.2)):
                return
            rospy.rostime.wallsleep(0.05)
        raise RuntimeError("ARM_ACTION_UNAVAILABLE")

    def _preposition_manipulation(self, deadline):
        self.publish_status("PREPOSITION_MANIPULATION")
        for service in ("/controller_manager/switch_controller",
                        "/gazebo/set_model_configuration"):
            rospy.wait_for_service(service, timeout=self._remaining(deadline))
        switch = rospy.ServiceProxy(
            "/controller_manager/switch_controller", SwitchController)
        stopped = switch(
            start_controllers=[],
            stop_controllers=["arm_controller", "gripper_controller"],
            strictness=SwitchControllerRequest.STRICT,
            start_asap=True, timeout=0.0)
        if not stopped.ok:
            raise RuntimeError("CONTROLLER_STOP_FAILED")
        configured = rospy.ServiceProxy(
            "/gazebo/set_model_configuration", SetModelConfiguration)(
                self.robot_model, self.model_description,
                self.joint_names, self.positions)
        if not configured.success:
            raise RuntimeError("MANIPULATION_PREPOSITION_FAILED:{}".format(
                configured.status_message))
        started = switch(
            start_controllers=["arm_controller", "gripper_controller"],
            stop_controllers=[],
            strictness=SwitchControllerRequest.STRICT,
            start_asap=True, timeout=0.0)
        if not started.ok:
            raise RuntimeError("CONTROLLER_RESTART_FAILED")
        # The first Gazebo update after restart may re-apply the controller's
        # pre-switch command.  Reassert the same audited observation
        # configuration, then require the real trajectory action to verify it.
        self.publish_status("POSTSTART_OBSERVATION_RESET")
        reset = rospy.ServiceProxy(
            "/gazebo/set_model_configuration", SetModelConfiguration)(
                self.robot_model, self.model_description,
                self.joint_names, self.positions)
        if not reset.success:
            raise RuntimeError("POSTSTART_PREPOSITION_FAILED:{}".format(
                reset.status_message))

    def _command_gripper_open(self, deadline):
        self.publish_status("COMMAND_GRIPPER_OPEN")
        self.gripper_client = actionlib.SimpleActionClient(
            "/gripper_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        if not self.gripper_client.wait_for_server(
                rospy.Duration(self._remaining(deadline))):
            raise RuntimeError("GRIPPER_ACTION_UNAVAILABLE")
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.joint_names = [self.gripper_joint]
        point = JointTrajectoryPoint()
        point.positions = [self.gripper_target]
        point.time_from_start = rospy.Duration(self.gripper_motion_time)
        goal.trajectory.points = [point]
        goal.trajectory.header.stamp = rospy.Time.now() + rospy.Duration(0.1)
        self.gripper_client.send_goal(goal)

    def _wait_stability(self, deadline):
        arm = ControllerStabilityGate(
            self.joint_names, self.positions, 0.0, self.stable_duration,
            self.position_tolerance, self.velocity_tolerance, 0.5)
        arm.arm(rospy.Time.now().to_sec())
        gripper = GripperStabilityWindow(
            self.gripper_target, self.gripper_position_tolerance,
            self.gripper_velocity_tolerance, self.gripper_settle_duration)
        self.publish_status("STABILIZE_GRIPPER")
        while not rospy.is_shutdown():
            remaining = self._remaining(deadline)
            try:
                message = rospy.wait_for_message(
                    "/joint_states", JointState, timeout=min(0.5, remaining))
            except rospy.ROSException:
                continue
            now_ros = rospy.Time.now().to_sec()
            count = min(len(message.name), len(message.position),
                        len(message.velocity))
            positions = dict(zip(message.name[:count],
                                 message.position[:count]))
            velocities = dict(zip(message.name[:count],
                                  message.velocity[:count]))
            arm_result = arm.evaluate(
                now_ros, now_ros, positions, velocities)
            if self.gripper_joint not in positions or \
                    self.gripper_joint not in velocities:
                gripper_ready = gripper.update(
                    time.monotonic(), float("nan"), float("nan"))
            else:
                gripper_ready = gripper.update(
                    time.monotonic(), positions[self.gripper_joint],
                    velocities[self.gripper_joint])
            state = self.gripper_client.get_state()
            if arm_result.state == "READY" and gripper_ready:
                return (arm_result, positions[self.gripper_joint],
                        velocities[self.gripper_joint], state)
        raise RuntimeError("ROS_SHUTDOWN")

    def _handoff(self, message):
        deadline = time.monotonic() + self.timeout
        try:
            self._preposition_manipulation(deadline)
            self._wait_arm_action_wall(deadline)
            self._execute_observation_trajectory(deadline)
            self._command_gripper_open(deadline)
            result = self._wait_stability(deadline)
            with self.lock:
                if self.forwarded:
                    return
                self.forwarded = True
                self.output.publish(message)
            self.publish_status(
                "MANIPULATION_READY", max_error=result[0].max_error,
                max_velocity=result[0].max_velocity,
                gripper_position=result[1], gripper_velocity=result[2],
                gripper_action_state=result[3],
                source_stamp_ns=int(message.header.stamp.to_nsec()))
        except (OSError, rospy.ROSException, RuntimeError) as error:
            if self.gripper_client is not None:
                self.gripper_client.cancel_all_goals()
            self.publish_status("FAILED", reason=str(error))

    def shutdown(self):
        if self.arm_client is not None:
            self.arm_client.cancel_all_goals()
        if self.gripper_client is not None:
            self.gripper_client.cancel_all_goals()


def main():
    rospy.init_node("m3_controller_stable_pose_relay")
    ControllerStablePoseRelay()
    rospy.spin()


if __name__ == "__main__":
    main()
