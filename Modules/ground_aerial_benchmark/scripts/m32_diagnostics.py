#!/usr/bin/env python3
"""Additive phase diagnostics for targeted M3.2 stabilization trials."""

import copy
import json
import math
import os
import pathlib
import threading
import time

import rospy
from control_msgs.msg import (FollowJointTrajectoryActionGoal,
                              FollowJointTrajectoryActionResult,
                              JointTrajectoryControllerState)
from gazebo_msgs.msg import LinkStates, ModelStates
from gazebo_msgs.srv import GetModelState
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import String


class M32Diagnostics(object):
    def __init__(self):
        self.output = pathlib.Path(rospy.get_param("~output_file"))
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.phase_history = []
        self.ground_status_history = []
        self.approach_status_history = []
        self.refine_status_history = []
        self.brick_phase_snapshots = []
        self.ground_state_snapshots = []
        self.target_sweep_rejections = []
        self.refine_cloud_samples = []
        self.refine_mask_samples = []
        self.arm_goal_history = []
        self.arm_result_history = []
        self.arm_tracking_samples = []
        self.latest_joint_positions = {}
        self.latest_joint_velocities = {}
        self.latest_brick_model_state = None
        self.latest_gripper_link_states = {}
        self.arm_goals = {}
        self.active_arm_goal_id = ""
        self.last_arm_tracking_sample = 0.0
        self.latest_ground_state = ""
        self.last_cloud_sample = 0.0
        self.last_mask_sample = 0.0
        self.get_model = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState)
        self.subscribers = [
            rospy.Subscriber("/m3/benchmark/phase", String,
                             self._phase_cb, queue_size=30),
            rospy.Subscriber("/ground_pick/status", String,
                             self._ground_cb, queue_size=50),
            rospy.Subscriber("/bunker/approach_status", String,
                             self._approach_cb, queue_size=50),
            rospy.Subscriber("/ground_pick/refine_status", String,
                             self._refine_cb, queue_size=100),
            rospy.Subscriber("/brick_rgbd_perception/points", PointCloud2,
                             self._cloud_cb, queue_size=2),
            rospy.Subscriber("/brick_rgbd_perception/mask", Image,
                             self._mask_cb, queue_size=2),
            rospy.Subscriber("/joint_states", JointState,
                             self._joint_cb, queue_size=20),
            rospy.Subscriber("/gazebo/model_states", ModelStates,
                             self._model_states_cb, queue_size=5),
            rospy.Subscriber("/gazebo/link_states", LinkStates,
                             self._link_states_cb, queue_size=5),
            rospy.Subscriber(
                "/arm_controller/follow_joint_trajectory/goal",
                FollowJointTrajectoryActionGoal, self._arm_goal_cb,
                queue_size=20),
            rospy.Subscriber(
                "/arm_controller/follow_joint_trajectory/result",
                FollowJointTrajectoryActionResult, self._arm_result_cb,
                queue_size=20),
            rospy.Subscriber(
                "/arm_controller/state", JointTrajectoryControllerState,
                self._arm_state_cb, queue_size=20),
        ]
        rospy.on_shutdown(self.write)

    @staticmethod
    def _payload(message):
        try:
            result = json.loads(message.data)
            return result if isinstance(result, dict) else None
        except (TypeError, ValueError):
            return None

    def _model(self, name):
        try:
            response = self.get_model(name, "world")
        except rospy.ServiceException:
            return None
        if not response.success:
            return None
        orientation = response.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z +
                   orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2))
        return {
            "position": [response.pose.position.x, response.pose.position.y,
                         response.pose.position.z],
            "yaw": yaw,
            "linear_speed": math.sqrt(
                response.twist.linear.x ** 2 +
                response.twist.linear.y ** 2 +
                response.twist.linear.z ** 2),
        }

    def _record(self, history, payload):
        if payload is None:
            return
        document = copy.deepcopy(payload)
        document["diagnostic_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            history.append(document)

    def _snapshot(self, state):
        return {
            "state": state,
            "wall_elapsed": time.monotonic() - self.started,
            "ros_stamp": rospy.Time.now().to_sec(),
            "brick": self._model("brick"),
            "bunker": self._model("bunker_aubo"),
        }

    def _phase_cb(self, message):
        payload = self._payload(message)
        self._record(self.phase_history, payload)
        if payload is None:
            return
        snapshot = self._snapshot(payload.get("state"))
        with self.lock:
            self.brick_phase_snapshots.append(snapshot)

    def _ground_cb(self, message):
        payload = self._payload(message)
        self._record(self.ground_status_history, payload)
        if payload is None:
            return
        state = payload.get("state", "")
        with self.lock:
            changed = bool(state and state != self.latest_ground_state)
            self.latest_ground_state = state
        if changed:
            snapshot = self._snapshot(state)
            with self.lock:
                self.ground_state_snapshots.append(snapshot)

    def _approach_cb(self, message):
        payload = self._payload(message)
        self._record(self.approach_status_history, payload)
        if payload is None:
            return
        rejected = payload.get("rejected_candidates", [])
        hits = [copy.deepcopy(item) for item in rejected
                if item.get("reason") == "TARGET_SWEEP_COLLISION"]
        if hits:
            with self.lock:
                self.target_sweep_rejections.extend(hits)

    def _refine_cb(self, message):
        payload = self._payload(message)
        if payload is None:
            payload = {"state": message.data, "raw": message.data}
        self._record(self.refine_status_history, payload)

    def _refine_active(self):
        with self.lock:
            return self.latest_ground_state in (
                "MOVING_OBSERVATION", "REFINING")

    def _cloud_cb(self, message):
        now = time.monotonic()
        if not self._refine_active() or now - self.last_cloud_sample < 0.5:
            return
        self.last_cloud_sample = now
        depths = [point[0] for point in point_cloud2.read_points(
            message, field_names=("z",), skip_nans=True)]
        sample = {
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "frame_id": message.header.frame_id,
            "point_count": int(message.width * message.height),
            "finite_depth_count": len(depths),
            "min_depth": min(depths) if depths else None,
            "max_depth": max(depths) if depths else None,
            "wall_elapsed": now - self.started,
        }
        with self.lock:
            self.refine_cloud_samples.append(sample)

    def _mask_cb(self, message):
        now = time.monotonic()
        if not self._refine_active() or now - self.last_mask_sample < 0.5:
            return
        self.last_mask_sample = now
        values = bytearray(message.data)
        active = []
        for row in range(message.height):
            offset = row * message.step
            active.extend((column, row) for column in range(message.width)
                          if values[offset + column])
        columns = [item[0] for item in active]
        rows = [item[1] for item in active]
        sample = {
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "pixel_count": len(active),
            "bounds": ([min(columns), min(rows), max(columns), max(rows)]
                       if active else None),
            "touches_image_border": bool(active and (
                min(columns) == 0 or min(rows) == 0 or
                max(columns) == message.width - 1 or
                max(rows) == message.height - 1)),
            "wall_elapsed": now - self.started,
        }
        with self.lock:
            self.refine_mask_samples.append(sample)

    def _joint_cb(self, message):
        with self.lock:
            self.latest_joint_positions = dict(zip(
                message.name, message.position))
            self.latest_joint_velocities = dict(zip(
                message.name, message.velocity))

    def _model_states_cb(self, message):
        try:
            index = message.name.index("brick")
        except ValueError:
            return
        pose = message.pose[index]
        twist = message.twist[index]
        state = {
            "position": [pose.position.x, pose.position.y, pose.position.z],
            "linear_velocity": [twist.linear.x, twist.linear.y,
                                twist.linear.z],
            "angular_velocity": [twist.angular.x, twist.angular.y,
                                 twist.angular.z],
            "linear_speed": math.sqrt(
                twist.linear.x ** 2 + twist.linear.y ** 2 +
                twist.linear.z ** 2),
            "angular_speed": math.sqrt(
                twist.angular.x ** 2 + twist.angular.y ** 2 +
                twist.angular.z ** 2),
        }
        with self.lock:
            self.latest_brick_model_state = state

    def _link_states_cb(self, message):
        selected = ("wrist_3_link", "ag95_body", "left_finger_pad",
                    "right_finger_pad")
        states = {}
        for index, full_name in enumerate(message.name):
            short_name = full_name.rsplit("::", 1)[-1]
            if short_name not in selected:
                continue
            pose = message.pose[index]
            twist = message.twist[index]
            states[short_name] = {
                "position": [pose.position.x, pose.position.y,
                             pose.position.z],
                "orientation": [pose.orientation.x, pose.orientation.y,
                                pose.orientation.z, pose.orientation.w],
                "linear_speed": math.sqrt(
                    twist.linear.x ** 2 + twist.linear.y ** 2 +
                    twist.linear.z ** 2),
                "angular_speed": math.sqrt(
                    twist.angular.x ** 2 + twist.angular.y ** 2 +
                    twist.angular.z ** 2),
            }
        if states:
            with self.lock:
                self.latest_gripper_link_states = states

    @staticmethod
    def _joint_values(names, values):
        return {name: values[index] for index, name in enumerate(names)
                if index < len(values)}

    def _arm_goal_cb(self, message):
        trajectory = message.goal.trajectory
        final = trajectory.points[-1] if trajectory.points else None
        names = list(trajectory.joint_names)
        with self.lock:
            measured = dict(self.latest_joint_positions)
            velocities = dict(self.latest_joint_velocities)
        target = self._joint_values(
            names, final.positions if final is not None else [])
        document = {
            "goal_id": message.goal_id.id,
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "joint_names": names,
            "point_count": len(trajectory.points),
            "duration": (final.time_from_start.to_sec()
                         if final is not None else None),
            "final_positions": target,
            "final_velocities": self._joint_values(
                names, final.velocities if final is not None else []),
            "measured_at_goal": measured,
            "velocity_at_goal": velocities,
            "initial_error": {
                name: target[name] - measured[name]
                for name in target if name in measured
            },
            "wall_elapsed": time.monotonic() - self.started,
        }
        with self.lock:
            self.arm_goals[message.goal_id.id] = copy.deepcopy(document)
            self.arm_goal_history.append(document)
            self.active_arm_goal_id = message.goal_id.id

    def _arm_state_cb(self, message):
        now = time.monotonic()
        with self.lock:
            active = self.active_arm_goal_id
            ground_state = self.latest_ground_state
            brick_model_state = copy.deepcopy(self.latest_brick_model_state)
            gripper_link_states = copy.deepcopy(
                self.latest_gripper_link_states)
        if (not active or ground_state != "PICKING" or
                now - self.last_arm_tracking_sample < 0.05):
            return
        self.last_arm_tracking_sample = now
        names = list(message.joint_names)
        sample = {
            "goal_id": active,
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "desired_position": self._joint_values(
                names, message.desired.positions),
            "desired_velocity": self._joint_values(
                names, message.desired.velocities),
            "actual_position": self._joint_values(
                names, message.actual.positions),
            "actual_velocity": self._joint_values(
                names, message.actual.velocities),
            "error_position": self._joint_values(
                names, message.error.positions),
            "error_velocity": self._joint_values(
                names, message.error.velocities),
            "brick_model_state": brick_model_state,
            "gripper_link_states": gripper_link_states,
            "wall_elapsed": now - self.started,
        }
        with self.lock:
            self.arm_tracking_samples.append(sample)

    def _arm_result_cb(self, message):
        with self.lock:
            goal = copy.deepcopy(self.arm_goals.get(
                message.status.goal_id.id, {}))
            measured = dict(self.latest_joint_positions)
            velocities = dict(self.latest_joint_velocities)
        target = goal.get("final_positions", {})
        document = {
            "goal_id": message.status.goal_id.id,
            "status": int(message.status.status),
            "status_text": message.status.text,
            "error_code": int(message.result.error_code),
            "error_string": message.result.error_string,
            "measured_at_result": measured,
            "velocity_at_result": velocities,
            "final_error": {
                name: target[name] - measured[name]
                for name in target if name in measured
            },
            "max_abs_velocity": (max(abs(value) for value in velocities.values())
                                 if velocities else None),
            "wall_elapsed": time.monotonic() - self.started,
        }
        with self.lock:
            self.arm_result_history.append(document)
            if self.active_arm_goal_id == message.status.goal_id.id:
                self.active_arm_goal_id = ""

    def write(self):
        with self.lock:
            payload = {
                "state": "RECORDED",
                "brick_phase_snapshots": self.brick_phase_snapshots,
                "ground_state_snapshots": self.ground_state_snapshots,
                "phase_history": self.phase_history,
                "ground_status_history": self.ground_status_history,
                "approach_status_history": self.approach_status_history,
                "target_sweep_rejections": self.target_sweep_rejections,
                "refine_status_history": self.refine_status_history,
                "refine_cloud_samples": self.refine_cloud_samples,
                "refine_mask_samples": self.refine_mask_samples,
                "arm_goal_history": self.arm_goal_history,
                "arm_result_history": self.arm_result_history,
                "arm_tracking_samples": self.arm_tracking_samples,
            }
        self.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.output.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        os.replace(str(temporary), str(self.output))


def main():
    rospy.init_node("m32_diagnostics")
    M32Diagnostics()
    rospy.spin()


if __name__ == "__main__":
    main()
