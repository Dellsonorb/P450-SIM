#!/usr/bin/env python3
"""Two-stage mobile-observation to fixed-manipulation compatibility handoff."""

import json
import subprocess
import threading
import time

import actionlib
import rosservice
import rospy
from aerial_ground_bridge.gripper_stability import GripperStabilityWindow
from control_msgs.msg import (FollowJointTrajectoryAction,
                              FollowJointTrajectoryGoal)
from controller_manager_msgs.srv import ListControllers, SwitchController
from controller_manager_msgs.srv import SwitchControllerRequest
from gazebo_msgs.srv import GetModelState, SetModelConfiguration, SpawnModel
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Empty
from trajectory_msgs.msg import JointTrajectoryPoint


class ControllerHandoffNode(object):
    """Reuse Ground 72bea5b's exact kinematic-refine/respawn ordering."""

    def __init__(self):
        self.controllers = list(rospy.get_param(
            "~controllers", [
                "joint_state_controller", "arm_controller",
                "gripper_controller"]))
        self.timeout = float(rospy.get_param("~timeout", 6.0))
        self.robot_model = rospy.get_param("~robot_model", "bunker_aubo")
        self.manipulation_description = rospy.get_param(
            "/m2_ground_manipulation_description")
        self.joint_names = list(rospy.get_param("~joint_names"))
        self.positions = list(rospy.get_param("~positions"))
        self.joint_tolerance = float(rospy.get_param(
            "~observation_joint_tolerance", 0.08))
        self.gripper_joint_name = rospy.get_param(
            "~gripper_joint_name", "left_outer_knuckle_joint")
        self.gripper_open_position = float(rospy.get_param(
            "~gripper_open_position", 0.0))
        self.gripper_position_tolerance = float(rospy.get_param(
            "~gripper_position_tolerance", 0.05))
        self.gripper_velocity_tolerance = float(rospy.get_param(
            "~gripper_velocity_tolerance", 0.10))
        self.gripper_settle_duration = float(rospy.get_param(
            "~gripper_settle_duration", 0.8))
        self.gripper_motion_time = float(rospy.get_param(
            "~gripper_motion_time", 2.0))
        self.gripper_stability = GripperStabilityWindow(
            self.gripper_open_position, self.gripper_position_tolerance,
            self.gripper_velocity_tolerance, self.gripper_settle_duration)
        if (not self.controllers or self.timeout <= 0.0 or
                self.gripper_motion_time <= 0.0 or
                len(self.joint_names) != 6 or len(self.positions) != 6):
            raise ValueError("valid controllers, timeout and observation pose required")

        self.lock = threading.RLock()
        self.observation_started = False
        self.manipulation_started = False
        self.handoff_started_ros_ns = None
        self.manipulation_started_ros_ns = None
        self.final_navigation_pose = None
        self.controller_spawner = None
        self.observation_process = None
        self.static_tf = None
        self.gripper_client = None
        self.gripper_action_state = None
        self.gripper_position = None
        self.gripper_velocity = None
        self.status_pub = rospy.Publisher(
            "/m2/controller_handoff/status", String, queue_size=10,
            latch=True)
        self.phase_sub = rospy.Subscriber(
            "/m2/step3/phase", String, self._phase_cb, queue_size=10)
        rospy.on_shutdown(self._shutdown)
        self._publish("WAITING")

    @staticmethod
    def _message_state(message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return message.data
        return str(payload.get("state", "")) if isinstance(payload, dict) else ""

    @staticmethod
    def _service_list():
        try:
            return set(rosservice.get_service_list())
        except rosservice.ROSServiceIOException:
            return set()

    def _controller_states(self):
        response = rospy.ServiceProxy(
            "/controller_manager/list_controllers", ListControllers)()
        return {
            item.name: item.state for item in response.controller
            if item.name in self.controllers
        }

    def _publish(self, state, reason="", joint_error=None):
        try:
            controller_states = self._controller_states()
        except rospy.ServiceException:
            controller_states = {}
        pose = self.final_navigation_pose
        payload = {
            "state": state,
            "reason": reason,
            "ros_stamp_ns": int(rospy.Time.now().to_nsec()),
            "wall_monotonic": time.monotonic(),
            "handoff_started_ros_ns": self.handoff_started_ros_ns,
            "manipulation_started_ros_ns": self.manipulation_started_ros_ns,
            "controllers": list(self.controllers),
            "controller_states": controller_states,
            "observation_joint_error": joint_error,
            "gripper_stability": {
                "joint": self.gripper_joint_name,
                "target": self.gripper_open_position,
                "position": self.gripper_position,
                "velocity": self.gripper_velocity,
                "position_tolerance": self.gripper_position_tolerance,
                "velocity_tolerance": self.gripper_velocity_tolerance,
                "settle_duration": self.gripper_settle_duration,
                "motion_time": self.gripper_motion_time,
                "action_state": self.gripper_action_state,
            },
            "final_navigation_pose": None if pose is None else {
                "position": [pose.position.x, pose.position.y, pose.position.z],
                "orientation": [pose.orientation.x, pose.orientation.y,
                                pose.orientation.z, pose.orientation.w],
            },
        }
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[M2_CONTROLLER_HANDOFF] %s",
                      json.dumps(payload, sort_keys=True))

    @staticmethod
    def _remaining(deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            raise RuntimeError("handoff_timeout")
        return remaining

    def _wait_service_absent(self, service, deadline):
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if service not in self._service_list():
                return True
            time.sleep(0.02)
        return False

    def _wait_controllers_running(self, deadline):
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                states = self._controller_states()
            except rospy.ServiceException:
                time.sleep(0.02)
                continue
            if all(states.get(name) == "running" for name in self.controllers):
                return True
            time.sleep(0.02)
        return False

    def _stop_manipulation_controllers(self):
        response = rospy.ServiceProxy(
            "/controller_manager/switch_controller", SwitchController)(
                start_controllers=[],
                stop_controllers=["arm_controller", "gripper_controller"],
                strictness=SwitchControllerRequest.STRICT,
                start_asap=True, timeout=0.0)
        return bool(response.ok)

    def _set_observation_configuration(self, model_param):
        response = rospy.ServiceProxy(
            "/gazebo/set_model_configuration", SetModelConfiguration)(
                self.robot_model, model_param,
                self.joint_names, self.positions)
        return bool(response.success)

    def _verify_observation(self, deadline):
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                message = rospy.wait_for_message(
                    "/joint_states", JointState,
                    timeout=min(0.5, self._remaining(deadline)))
            except rospy.ROSException:
                continue
            measured = dict(zip(message.name, message.position))
            if any(name not in measured for name in self.joint_names):
                continue
            error = max(abs(measured[name] - target)
                        for name, target in zip(self.joint_names,
                                                self.positions))
            if error <= self.joint_tolerance:
                return error
        raise RuntimeError("observation_joint_verification_timeout")

    def _prepare_observation(self):
        deadline = time.monotonic() + self.timeout
        try:
            for service in (
                    "/gazebo/get_model_state",
                    "/gazebo/set_model_configuration",
                    "/controller_manager/switch_controller"):
                rospy.wait_for_service(service, timeout=self._remaining(deadline))
            response = rospy.ServiceProxy(
                "/gazebo/get_model_state", GetModelState)(
                    self.robot_model, "world")
            if not response.success:
                raise RuntimeError("final_navigation_pose_unavailable")
            self.final_navigation_pose = response.pose

            self._publish("STOPPING_CONTROLLERS")
            if not self._stop_manipulation_controllers():
                raise RuntimeError("controller_stop_failed")
            self._publish("PREPOSITION_OBSERVATION")
            if not self._set_observation_configuration("robot_description"):
                raise RuntimeError("observation_preposition_failed")
            error = self._verify_observation(deadline)
            self._publish("OBSERVATION_READY", joint_error=error)
        except (OSError, rospy.ROSException, rospy.ServiceException,
                RuntimeError) as error:
            self._publish("FAILED", str(error))

    def _delete_navigation_model(self, deadline):
        remaining = min(3.0, self._remaining(deadline))
        process = subprocess.run([
            "timeout", "--signal=TERM", "--kill-after=2s",
            "{:.3f}s".format(remaining), "rosservice", "call",
            "/gazebo/delete_model",
            "model_name: '{}'".format(self.robot_model),
        ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            check=False, text=True)
        return process.returncode == 0 and "success: True" in process.stdout

    def _unpause_safely(self):
        try:
            rospy.ServiceProxy("/gazebo/unpause_physics", Empty)()
        except rospy.ServiceException:
            pass

    def _spawn_fixed_model(self, deadline):
        pose = self.final_navigation_pose
        spawn_pose = Pose()
        spawn_pose.position.x = pose.position.x
        spawn_pose.position.y = pose.position.y
        spawn_pose.position.z = 0.0
        spawn_pose.orientation = pose.orientation
        rospy.wait_for_service(
            "/gazebo/spawn_urdf_model", timeout=self._remaining(deadline))
        response = rospy.ServiceProxy(
            "/gazebo/spawn_urdf_model", SpawnModel)(
                self.robot_model, self.manipulation_description, "/",
                spawn_pose, "world")
        return bool(response.success)

    def _initialize_new_controller_manager(self, deadline):
        self._unpause_safely()
        rospy.wait_for_service(
            "/controller_manager/load_controller",
            timeout=self._remaining(deadline))
        rospy.ServiceProxy("/gazebo/pause_physics", Empty)()

    def _start_new_controllers(self, deadline):
        self.controller_spawner = subprocess.Popen([
            "rosrun", "controller_manager", "spawner",
        ] + self.controllers + ["__name:=m2_manipulation_controller_spawner"])
        time.sleep(min(0.35, self._remaining(deadline)))
        self._unpause_safely()
        return self._wait_controllers_running(deadline)

    def _start_static_tf(self):
        pose = self.final_navigation_pose
        self.static_tf = subprocess.Popen([
            "rosrun", "tf", "static_transform_publisher",
            str(pose.position.x), str(pose.position.y), str(pose.position.z),
            str(pose.orientation.x), str(pose.orientation.y),
            str(pose.orientation.z), str(pose.orientation.w),
            "odom", "base_link", "100",
        ])

    def _execute_frozen_observation_trajectory(self, deadline):
        # Reuse the exact Ground Step 3A executable.  Private parameters are
        # installed under its audited child node name before launch.
        child = "/m2_manipulation_observation"
        rospy.set_param(child + "/joint_names", self.joint_names)
        rospy.set_param(child + "/positions", self.positions)
        rospy.set_param(child + "/duration", float(rospy.get_param(
            "~duration", 5.0)))
        rospy.set_param(child + "/goal_tolerance", self.joint_tolerance)
        self.observation_process = subprocess.Popen([
            "rosrun", "bunker_aubo_gazebo",
            "move_to_camera_observation.py",
            "__name:=m2_manipulation_observation",
        ])
        try:
            return self.observation_process.wait(
                timeout=self._remaining(deadline)) == 0
        except subprocess.TimeoutExpired:
            self.observation_process.terminate()
            try:
                self.observation_process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.observation_process.kill()
                self.observation_process.wait()
            return False

    def _verify_gripper_stable(self, deadline):
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            message = rospy.wait_for_message(
                "/joint_states", JointState,
                timeout=min(0.5, self._remaining(deadline)))
            positions = dict(zip(message.name, message.position))
            velocities = dict(zip(message.name, message.velocity))
            if (self.gripper_joint_name not in positions or
                    self.gripper_joint_name not in velocities):
                self.gripper_stability.update(
                    time.monotonic(), float("nan"), float("nan"))
                continue
            self.gripper_position = positions[self.gripper_joint_name]
            self.gripper_velocity = velocities[self.gripper_joint_name]
            if self.gripper_stability.update(
                    time.monotonic(), self.gripper_position,
                    self.gripper_velocity):
                return True
        raise RuntimeError("gripper_stability_timeout")

    def _command_gripper_open(self, deadline):
        self.gripper_client = actionlib.SimpleActionClient(
            "/gripper_controller/follow_joint_trajectory",
            FollowJointTrajectoryAction)
        if not self.gripper_client.wait_for_server(
                rospy.Duration(self._remaining(deadline))):
            raise RuntimeError("gripper_open_command_failed")
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.joint_names = [self.gripper_joint_name]
        point = JointTrajectoryPoint()
        point.positions = [self.gripper_open_position]
        point.time_from_start = rospy.Duration(self.gripper_motion_time)
        goal.trajectory.points = [point]
        try:
            self.gripper_client.send_goal(goal)
            self.gripper_action_state = self.gripper_client.get_state()
        except rospy.ROSException as error:
            raise RuntimeError("gripper_open_command_failed:{}".format(error))

    def _prepare_manipulation(self):
        deadline = time.monotonic() + self.timeout
        try:
            if self.final_navigation_pose is None:
                raise RuntimeError("observation_handoff_not_completed")
            self._publish("DELETE_NAVIGATION_MODEL")
            if not self._delete_navigation_model(deadline):
                raise RuntimeError("navigation_model_delete_failed")
            if not self._wait_service_absent(
                    "/controller_manager/load_controller", deadline):
                raise RuntimeError("old_controller_manager_remained")

            rospy.ServiceProxy("/gazebo/pause_physics", Empty)()
            self._publish("SPAWN_FIXED_MODEL")
            if not self._spawn_fixed_model(deadline):
                raise RuntimeError("fixed_model_spawn_failed")
            self._initialize_new_controller_manager(deadline)

            self._publish("PREPOSITION_MANIPULATION")
            if not self._set_observation_configuration(
                    "m2_ground_manipulation_description"):
                raise RuntimeError("manipulation_preposition_failed")
            self._start_static_tf()

            self._publish("STARTING_CONTROLLERS")
            if not self._start_new_controllers(deadline):
                raise RuntimeError("new_controllers_not_running")
            self._publish("EXECUTE_OBSERVATION_TRAJECTORY")
            if not self._execute_frozen_observation_trajectory(deadline):
                raise RuntimeError("observation_trajectory_failed")
            self._publish("COMMAND_GRIPPER_OPEN")
            self._command_gripper_open(deadline)
            self._publish("STABILIZE_GRIPPER")
            if not self._verify_gripper_stable(deadline):
                raise RuntimeError("gripper_stability_timeout")
            self.gripper_action_state = self.gripper_client.get_state()
            self._publish("MANIPULATION_READY")
        except (OSError, rospy.ROSException, rospy.ServiceException,
                RuntimeError) as error:
            self._unpause_safely()
            self._publish("FAILED", str(error))

    def _phase_cb(self, message):
        phase = self._message_state(message)
        with self.lock:
            if phase == "MANIPULATION_PREPARE" and not self.observation_started:
                self.observation_started = True
                self.handoff_started_ros_ns = int(rospy.Time.now().to_nsec())
                worker = threading.Thread(target=self._prepare_observation)
                worker.daemon = True
                worker.start()
            elif (phase == "MANIPULATION_HANDOFF" and
                  self.observation_started and not self.manipulation_started):
                self.manipulation_started = True
                self.manipulation_started_ros_ns = int(
                    rospy.Time.now().to_nsec())
                worker = threading.Thread(target=self._prepare_manipulation)
                worker.daemon = True
                worker.start()

    def _shutdown(self):
        for process in (self.static_tf, self.controller_spawner,
                        self.observation_process):
            if process is not None and process.poll() is None:
                process.terminate()


def main():
    rospy.init_node("m2_controller_handoff")
    ControllerHandoffNode()
    rospy.spin()


if __name__ == "__main__":
    main()
