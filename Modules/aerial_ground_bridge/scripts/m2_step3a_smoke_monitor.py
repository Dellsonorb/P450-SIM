#!/usr/bin/env python3
"""Observe one frozen Ground refine/pick smoke without commanding the robot."""

import json
import math
import os
import re
import threading
import time

import rosnode
import rospy
import tf
import tf.transformations as transformations
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.srv import GetJointProperties, GetModelState
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from std_msgs.msg import String

from aerial_ground_bridge.step3a_metrics import (
    ManipulationProgress,
    planar_pose_error,
    static_base_safe,
    step3a_acceptance_passed,
)


FORBIDDEN_NODE_TOKENS = (
    "/mavros",
    "/px4",
    "/aerial_viewpoint",
    "/aerial_brick",
    "/aerial_ground_bridge",
    "/one_shot_relay",
    "/approach_pose_generator",
    "/move_base",
    "/heading_gate",
    "/ground_pick_orchestrator",
    "/initial_discovery",
)
REQUIRED_CONTROLLERS = {
    "joint_state_controller",
    "arm_controller",
    "gripper_controller",
}
OBSERVATION_PATTERN = re.compile(
    r"maximum joint error\s+([0-9]+(?:\.[0-9]+)?)\s+rad")


def _finite(values):
    return all(math.isfinite(float(value)) for value in values)


def _pose_tuple(pose):
    quaternion = pose.orientation
    yaw = transformations.euler_from_quaternion((
        quaternion.x, quaternion.y, quaternion.z, quaternion.w))[2]
    return (float(pose.position.x), float(pose.position.y), float(yaw))


def _pose_document(pose):
    return {
        "position": [
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
        ],
        "orientation": [
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        ],
        "yaw": _pose_tuple(pose)[2],
    }


class Step3ASmokeMonitor(object):
    def __init__(self):
        self.result_file = rospy.get_param(
            "~result_file", "/tmp/m2_step3a_static_smoke.json")
        self.timeout = float(rospy.get_param("~timeout", 120.0))
        self.minimum_lift = float(rospy.get_param("~minimum_lift", 0.10))
        self.maximum_base_xy = float(rospy.get_param(
            "~maximum_base_xy_drift", 0.005))
        self.maximum_base_yaw = float(rospy.get_param(
            "~maximum_base_yaw_drift", 0.01))
        self.maximum_base_linear = float(rospy.get_param(
            "~maximum_base_linear_speed", 0.01))
        self.maximum_base_angular = float(rospy.get_param(
            "~maximum_base_angular_speed", 0.02))
        if self.timeout <= 0.0 or self.minimum_lift <= 0.0:
            raise ValueError("timeout and minimum lift must be positive")

        self.lock = threading.RLock()
        self.started_wall = time.monotonic()
        self.progress = ManipulationProgress()
        self.rgb_frames = 0
        self.depth_frames = 0
        self.rgb_metadata = {}
        self.depth_metadata = {}
        self.color_info = None
        self.depth_info = None
        self.point_count = 0
        self.latest_debug_pose = None
        self.official_pose = None
        self.official_pose_count = 0
        self.official_pose_valid = False
        self.pose_error = None
        self.visual_status = "STARTING"
        self.observation_reached = False
        self.observation_joint_error = None
        self.joint_state_count = 0
        self.latest_joints = {}
        self.timings = {}
        self.terminal = False
        self.failure_stage = ""
        self.failure_detail = ""
        self.initial_brick = None
        self.initial_bunker = None
        self.final_brick = None
        self.final_bunker = None

        self.tf_listener = tf.TransformListener()
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState)
        self.get_joint_properties = rospy.ServiceProxy(
            "/gazebo/get_joint_properties", GetJointProperties)
        self.list_controllers = rospy.ServiceProxy(
            "/controller_manager/list_controllers", ListControllers)

        rospy.Subscriber(
            "/camera/color/image_raw", Image, self.rgb_callback,
            queue_size=2)
        rospy.Subscriber(
            "/camera/depth/image_rect_raw", Image, self.depth_callback,
            queue_size=2)
        rospy.Subscriber(
            "/camera/color/camera_info", CameraInfo,
            self.color_info_callback, queue_size=2)
        rospy.Subscriber(
            "/camera/depth/camera_info", CameraInfo,
            self.depth_info_callback, queue_size=2)
        rospy.Subscriber(
            "/brick_rgbd_perception/points", PointCloud2,
            self.point_callback, queue_size=2)
        rospy.Subscriber(
            "/brick_pose_estimator/pose_debug", PoseStamped,
            self.debug_pose_callback, queue_size=2)
        rospy.Subscriber(
            "/visual_pick/status", String, self.status_callback,
            queue_size=10)
        rospy.Subscriber(
            "/brick_pose", PoseStamped, self.official_pose_callback,
            queue_size=5)
        rospy.Subscriber(
            "/joint_states", JointState, self.joint_state_callback,
            queue_size=5)
        rospy.Subscriber(
            "/rosout_agg", Log, self.log_callback, queue_size=100)

    def _elapsed(self):
        return time.monotonic() - self.started_wall

    def rgb_callback(self, message):
        if (message.encoding not in ("rgb8", "bgr8") or
                message.width <= 0 or message.height <= 0):
            return
        with self.lock:
            self.rgb_frames += 1
            self.rgb_metadata = {
                "encoding": message.encoding,
                "width": int(message.width),
                "height": int(message.height),
                "frame_id": message.header.frame_id,
                "last_stamp_ns": int(message.header.stamp.to_nsec()),
            }

    def depth_callback(self, message):
        if (message.encoding != "32FC1" or
                message.width <= 0 or message.height <= 0):
            return
        with self.lock:
            self.depth_frames += 1
            self.depth_metadata = {
                "encoding": message.encoding,
                "width": int(message.width),
                "height": int(message.height),
                "frame_id": message.header.frame_id,
                "last_stamp_ns": int(message.header.stamp.to_nsec()),
            }

    def color_info_callback(self, message):
        with self.lock:
            self.color_info = message

    def depth_info_callback(self, message):
        with self.lock:
            self.depth_info = message

    def point_callback(self, message):
        with self.lock:
            self.point_count = max(
                self.point_count, int(message.width) * int(message.height))

    def debug_pose_callback(self, message):
        with self.lock:
            self.latest_debug_pose = {
                "frame_id": message.header.frame_id,
                "stamp_ns": int(message.header.stamp.to_nsec()),
                "pose": _pose_document(message.pose),
            }

    def status_callback(self, message):
        with self.lock:
            self.visual_status = message.data
            if message.data == "POSE_PUBLISHED":
                self.progress.observe("POSE_PUBLISHED")
                self.timings.setdefault("pose_published", self._elapsed())
            elif message.data.startswith("PERCEPTION_REJECTED:"):
                self.failure_stage = "refine"
                self.failure_detail = message.data
                self.terminal = True

    def official_pose_callback(self, message):
        with self.lock:
            self.official_pose_count += 1
            self.official_pose = {
                "frame_id": message.header.frame_id,
                "stamp_ns": int(message.header.stamp.to_nsec()),
                "pose": _pose_document(message.pose),
            }
            quaternion = message.pose.orientation
            values = (
                message.header.stamp.to_sec(),
                message.pose.position.x,
                message.pose.position.y,
                message.pose.position.z,
                quaternion.x, quaternion.y, quaternion.z, quaternion.w,
            )
            norm = math.sqrt(
                quaternion.x * quaternion.x + quaternion.y * quaternion.y +
                quaternion.z * quaternion.z + quaternion.w * quaternion.w)
            self.official_pose_valid = (
                message.header.frame_id == "aubo_i5_base_link"
                and message.header.stamp.to_nsec() > 0
                and _finite(values)
                and 0.99 <= norm <= 1.01
            )
            self.timings.setdefault("official_pose", self._elapsed())
        self._capture_pose_error(message)

    def _capture_pose_error(self, message):
        try:
            state = self.get_model_state("brick", "world")
            if not state.success:
                return
            truth = PoseStamped()
            truth.header.frame_id = "world"
            truth.header.stamp = message.header.stamp
            truth.pose = state.pose
            self.tf_listener.waitForTransform(
                "aubo_i5_base_link", "world", message.header.stamp,
                rospy.Duration(1.0))
            transformed = self.tf_listener.transformPose(
                "aubo_i5_base_link", truth)
            estimate_position = message.pose.position
            truth_position = transformed.pose.position
            planar = planar_pose_error(
                _pose_tuple(message.pose), _pose_tuple(transformed.pose))
            error = {
                "xy": planar["xy"],
                "yaw": planar["yaw"],
                "z": abs(estimate_position.z - truth_position.z),
            }
            error["position"] = math.sqrt(
                error["xy"] * error["xy"] + error["z"] * error["z"])
            with self.lock:
                self.pose_error = error
        except (rospy.ServiceException, rospy.ROSException, tf.Exception):
            return

    def joint_state_callback(self, message):
        with self.lock:
            self.joint_state_count += 1
            self.latest_joints = {
                name: float(position)
                for name, position in zip(message.name, message.position)
                if math.isfinite(float(position))
            }

    def log_callback(self, message):
        text = message.msg
        with self.lock:
            if (message.name == "/move_to_camera_observation" and
                    "D435 observation pose reached" in text):
                self.observation_reached = True
                match = OBSERVATION_PATTERN.search(text)
                if match:
                    self.observation_joint_error = float(match.group(1))
                self.timings.setdefault("observation_reached", self._elapsed())
                return
            if message.name != "/brick_pick_node":
                return
            if "[MOVE_PREGRASP]" in text and "executing" in text:
                self.progress.observe("PLAN_EXECUTING")
                self.timings.setdefault("plan_executing", self._elapsed())
            if ("[VERIFY_GRASP]" in text and "attached" in text and
                    "[ERROR]" not in text):
                self.progress.observe("BRICK_ATTACHED")
                self.timings.setdefault("brick_attached", self._elapsed())
            if "[SUCCESS]" in text:
                self.progress.observe("PICK_SUCCESS")
                self.timings.setdefault("pick_success", self._elapsed())
                self.terminal = True
            elif "[ERROR]" in text:
                self.failure_stage = "pick"
                self.failure_detail = text
                self.terminal = True

    def _camera_info_document(self):
        with self.lock:
            color = self.color_info
            depth = self.depth_info
        if color is None or depth is None:
            return False, {}
        color_k = tuple(float(value) for value in color.K)
        depth_k = tuple(float(value) for value in depth.K)
        valid = (
            color.width > 0 and color.height > 0
            and color.width == depth.width and color.height == depth.height
            and color.header.frame_id == "camera_color_optical_frame"
            and depth.header.frame_id == "camera_depth_optical_frame"
            and _finite(color_k + depth_k)
            and color.K[0] > 0.0 and color.K[4] > 0.0
            and all(abs(a - b) <= 1e-6
                    for a, b in zip(color_k, depth_k))
        )
        return valid, {
            "color_frame": color.header.frame_id,
            "depth_frame": depth.header.frame_id,
            "width": int(color.width),
            "height": int(color.height),
            "color_K": list(color_k),
            "depth_K": list(depth_k),
        }

    def _model_state(self, model_name):
        try:
            response = self.get_model_state(model_name, "world")
        except rospy.ServiceException:
            return None
        if not response.success:
            return None
        return {
            "pose": _pose_document(response.pose),
            "linear_speed": math.sqrt(
                response.twist.linear.x ** 2 + response.twist.linear.y ** 2),
            "angular_speed": abs(float(response.twist.angular.z)),
        }

    def _controllers(self):
        try:
            response = self.list_controllers()
        except rospy.ServiceException:
            return [], False
        controllers = sorted(
            {item.name: item.state for item in response.controller}.items())
        running = {name for name, state in controllers if state == "running"}
        return [
            {"name": name, "state": state}
            for name, state in controllers
        ], REQUIRED_CONTROLLERS.issubset(running)

    def _gripper_joint(self):
        try:
            response = self.get_joint_properties("left_outer_knuckle_joint")
        except rospy.ServiceException:
            return None
        if not response.success:
            return None
        return {
            "position": list(response.position),
            "rate": list(response.rate),
        }

    def _forbidden_nodes(self):
        try:
            nodes = rosnode.get_node_names()
        except rosnode.ROSNodeIOException:
            return ["<node_graph_unavailable>"]
        return sorted(
            node for node in nodes
            if any(token in node.lower() for token in FORBIDDEN_NODE_TOKENS))

    def _capture_initial_state(self):
        deadline = time.monotonic() + 20.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            brick = self._model_state("brick")
            bunker = self._model_state("bunker_aubo")
            if brick is not None and bunker is not None:
                self.initial_brick = brick
                self.initial_bunker = bunker
                self.timings["models_ready"] = self._elapsed()
                return True
            rospy.rostime.wallsleep(0.1)
        return False

    def _result(self):
        camera_info_valid, camera_info = self._camera_info_document()
        controllers, controllers_ready = self._controllers()
        self.final_brick = self._model_state("brick")
        self.final_bunker = self._model_state("bunker_aubo")
        initial_brick_z = (
            self.initial_brick["pose"]["position"][2]
            if self.initial_brick else None)
        final_brick_z = (
            self.final_brick["pose"]["position"][2]
            if self.final_brick else None)
        lift_distance = (
            final_brick_z - initial_brick_z
            if initial_brick_z is not None and final_brick_z is not None
            else 0.0)
        base_error = None
        base_safe = False
        if self.initial_bunker is not None and self.final_bunker is not None:
            initial_pose = (
                self.initial_bunker["pose"]["position"][0],
                self.initial_bunker["pose"]["position"][1],
                self.initial_bunker["pose"]["yaw"],
            )
            final_pose = (
                self.final_bunker["pose"]["position"][0],
                self.final_bunker["pose"]["position"][1],
                self.final_bunker["pose"]["yaw"],
            )
            base_error = planar_pose_error(initial_pose, final_pose)
            base_safe = static_base_safe(
                initial_pose, final_pose,
                self.final_bunker["linear_speed"],
                self.final_bunker["angular_speed"],
                self.maximum_base_xy, self.maximum_base_yaw,
                self.maximum_base_linear, self.maximum_base_angular)
        with self.lock:
            payload = {
                "rgb_frames": self.rgb_frames,
                "depth_frames": self.depth_frames,
                "rgb": self.rgb_metadata,
                "depth": self.depth_metadata,
                "camera_info_valid": camera_info_valid,
                "camera_info": camera_info,
                "point_count": self.point_count,
                "latest_debug_pose": self.latest_debug_pose,
                "visual_status": self.visual_status,
                "observation_reached": self.observation_reached,
                "observation_joint_error": self.observation_joint_error,
                "controllers": controllers,
                "controllers_ready": controllers_ready,
                "official_pose_count": self.official_pose_count,
                "official_pose_frame": (
                    self.official_pose["frame_id"]
                    if self.official_pose else ""),
                "official_pose_valid": self.official_pose_valid,
                "official_pose": self.official_pose,
                "pose_error": self.pose_error,
                "joint_state_count": self.joint_state_count,
                "latest_joints": self.latest_joints,
                "initial_brick": self.initial_brick,
                "final_brick": self.final_brick,
                "initial_brick_z": initial_brick_z,
                "final_brick_z": final_brick_z,
                "lift_distance": lift_distance,
                "physical_lift_success": lift_distance >= self.minimum_lift,
                "initial_bunker": self.initial_bunker,
                "final_bunker": self.final_bunker,
                "static_base_error": base_error,
                "static_base_safe": base_safe,
                "gripper_joint": self._gripper_joint(),
                "forbidden_nodes": self._forbidden_nodes(),
                "timings": dict(self.timings),
                "total_wall_duration": self._elapsed(),
                "failure_stage": self.failure_stage,
                "failure_detail": self.failure_detail,
            }
            payload.update(self.progress.as_dict())
        payload["success"] = step3a_acceptance_passed(
            payload, self.minimum_lift)
        if not payload["success"] and not payload["failure_stage"]:
            payload["failure_stage"] = "acceptance"
            payload["failure_detail"] = "one or more static smoke criteria failed"
        return payload

    def _write_result(self, payload):
        directory = os.path.dirname(os.path.abspath(self.result_file))
        os.makedirs(directory, exist_ok=True)
        temporary = self.result_file + ".tmp.{}".format(os.getpid())
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, sort_keys=True)
            stream.write("\n")
        os.replace(temporary, self.result_file)
        rospy.loginfo("[M2_STEP3A_RESULT] %s", json.dumps(
            payload, sort_keys=True))

    def run(self):
        try:
            for service in (
                    "/gazebo/get_model_state",
                    "/gazebo/get_joint_properties",
                    "/controller_manager/list_controllers"):
                rospy.wait_for_service(service, timeout=20.0)
            if not self._capture_initial_state():
                self.failure_stage = "startup"
                self.failure_detail = "Gazebo robot/Brick models unavailable"
                self._write_result(self._result())
                return 2
            while not rospy.is_shutdown():
                with self.lock:
                    terminal = self.terminal
                if terminal:
                    rospy.rostime.wallsleep(1.0)
                    payload = self._result()
                    self._write_result(payload)
                    return 0 if payload["success"] else 2
                if self._elapsed() > self.timeout:
                    self.failure_stage = "timeout"
                    self.failure_detail = "static smoke wall timeout"
                    payload = self._result()
                    self._write_result(payload)
                    return 2
                rospy.rostime.wallsleep(0.1)
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.failure_stage = "startup"
            self.failure_detail = str(error)
            self._write_result(self._result())
            return 2


def main():
    rospy.init_node("m2_step3a_smoke_monitor")
    return Step3ASmokeMonitor().run()


if __name__ == "__main__":
    raise SystemExit(main())
