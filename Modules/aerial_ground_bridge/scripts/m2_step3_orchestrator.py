#!/usr/bin/env python3
"""Orchestrate one complete, fail-closed P450-to-Ground pick task."""

import json
import math
import os
import pathlib
import re
import threading
import time

import rosnode
import rospy
import tf
import tf2_ros
import yaml
from actionlib_msgs.msg import GoalID
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.srv import GetJointProperties, GetModelState
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from prometheus_msgs.msg import UAVCommand, UAVState
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf.transformations import euler_from_quaternion

from aerial_ground_bridge.bridge_core import measurement_key, parse_quality
from aerial_ground_bridge.one_shot import parse_bridge_publication
from aerial_ground_bridge.preflight import load_scenario
from aerial_ground_bridge.step2_metrics import (
    StopWindow,
    normalize_angle,
    pose_error,
    transform_planar_pose,
)
from aerial_ground_bridge.step3_orchestration import Step3StateMachine
from aerial_ground_bridge.step3_metrics import step3_acceptance_passed
from aerial_ground_bridge.step3a_metrics import (
    ManipulationProgress,
    planar_pose_error,
)


REQUIRED_CONTROLLERS = {
    "joint_state_controller", "arm_controller", "gripper_controller",
}
ARM_JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)
OBSERVATION_PATTERN = re.compile(
    r"maximum joint error\s+([0-9]+(?:\.[0-9]+)?)\s+rad")


def _finite(values):
    return all(math.isfinite(float(value)) for value in values)


def _yaw(orientation):
    return euler_from_quaternion((
        orientation.x, orientation.y, orientation.z, orientation.w))[2]


def _pose_values(message):
    return (
        float(message.pose.position.x), float(message.pose.position.y),
        float(message.pose.position.z), float(_yaw(message.pose.orientation)),
    )


def _pose_document(message):
    values = _pose_values(message)
    return {
        "frame_id": message.header.frame_id,
        "stamp_ns": int(message.header.stamp.to_nsec()),
        "stamp_secs": int(message.header.stamp.secs),
        "stamp_nsecs": int(message.header.stamp.nsecs),
        "seq": int(message.header.seq),
        "position": list(values[:3]),
        "orientation": [
            float(message.pose.orientation.x),
            float(message.pose.orientation.y),
            float(message.pose.orientation.z),
            float(message.pose.orientation.w),
        ],
        "yaw": values[3],
    }


def _gazebo_pose_document(response):
    pose = PoseStamped()
    pose.header.frame_id = "world"
    pose.pose = response.pose
    document = _pose_document(pose)
    document.update({
        "linear_speed": math.sqrt(
            response.twist.linear.x ** 2
            + response.twist.linear.y ** 2
            + response.twist.linear.z ** 2),
        "angular_speed": math.sqrt(
            response.twist.angular.x ** 2
            + response.twist.angular.y ** 2
            + response.twist.angular.z ** 2),
    })
    return document


def _message_key(message):
    return measurement_key(
        int(message.header.stamp.secs), int(message.header.stamp.nsecs),
        int(message.header.seq))


def _key_document(key):
    if key is None:
        return None
    return {"secs": key.secs, "nsecs": key.nsecs, "seq": key.seq}


def _yaw_error_pi(first, second):
    difference = abs(normalize_angle(float(first) - float(second)))
    return min(difference, abs(math.pi - difference))


class M2Step3Orchestrator(object):
    """Observe frozen nodes and own only cross-stage transitions/fail-safe."""

    def __init__(self):
        self.uav_id = int(rospy.get_param("~uav_id", 1))
        self.result_file = pathlib.Path(rospy.get_param("~result_file"))
        self.provenance_file = pathlib.Path(rospy.get_param("~provenance_file"))
        self.scenario = load_scenario(rospy.get_param("~scenario_file"))
        timeout_file = rospy.get_param(
            "~timeout_file",
            os.path.join(os.path.dirname(os.path.dirname(__file__)),
                         "config", "m2_step3_timeouts.yaml"))
        with open(timeout_file, "r", encoding="utf-8") as stream:
            timeout_config = yaml.safe_load(stream)
        self.minimum_lift = float(rospy.get_param("~minimum_lift", 0.10))
        self.timeouts = dict(timeout_config["stage_timeouts"])
        self.stop_duration = float(timeout_config["stop_duration"])
        self.input_freshness = float(timeout_config["input_freshness"])
        self.landing_settle_duration = float(
            timeout_config["landing_settle_duration"])
        self.landing_maximum_z = float(timeout_config["landing_maximum_z"])
        self.landing_maximum_linear_speed = float(
            timeout_config["landing_maximum_linear_speed"])
        self.failure_shutdown_duration = float(
            timeout_config["failure_shutdown_duration"])
        self.land_command_period = float(timeout_config["land_command_period"])
        with self.provenance_file.open("r", encoding="utf-8") as stream:
            self.provenance = json.load(stream)

        self.lock = threading.RLock()
        self.started_wall = time.monotonic()
        self.machine = Step3StateMachine(
            self.timeouts, self.minimum_lift, self.started_wall)
        self.stop_window = StopWindow(
            self.stop_duration,
            timeout_config["stop_linear_threshold"],
            timeout_config["stop_angular_threshold"],
            timeout_config["stop_maximum_sample_gap"],
        )
        self.progress = ManipulationProgress()
        self.phase_history = []
        self.timings = {}
        self.failure_detail = ""
        self.failure_started = None
        self.result_written = False

        self.aerial_rgb_frames = 0
        self.aerial_depth_frames = 0
        self.ground_rgb_frames = 0
        self.ground_depth_frames = 0
        self.color_info = None
        self.depth_info = None
        self.point_count = 0
        self.latest_debug_pose = None
        self.joint_state_count = 0
        self.latest_joints = {}
        self.navigation_initial_joints = {}
        self.navigation_terminal_joints = {}
        self.navigation_joint_max_abs = None
        self.p450_ground_clearance_xy = None
        self.p450_ground_minimum_clearance = float(
            self.scenario.geometry["p450_manipulation_clearance"])
        self.observation_reached = False
        self.observation_joint_error = None
        self.controller_handoff_started = False
        self.controller_handoff_status = None
        self.controller_handoff_history = []
        self.visual_status = "UNSEEN"
        self.refined_pose = None
        self.official_pose = None
        self.official_pose_count = 0
        self.official_pose_valid = False
        self.refine_pose_error = None

        self.m1_poses = {}
        self.m1_quality = {}
        self.bridge_poses = {}
        self.bridge_status = {}
        self.forwarded_key = None
        self.relay_forwarded_count = 0
        self.relay_ignored_count = 0
        self.relay_history = []
        self.relay_status = None
        self.preflight_status = None
        self.preflight_history = []
        self.viewpoint_history = []
        self.approach_pose = None
        self.approach_history = []
        self.approach_payloads = []
        self.heading_history = []

        self.latest_command = None
        self.latest_command_at = None
        self.latest_odom_pose = None
        self.latest_odom_twist = None
        self.latest_odom_at = None
        self.initial_models = {}
        self.refine_bunker = None
        self.final_models = {}

        self.uav_state = None
        self.p450_ever_armed = False
        self.landing_requested = False
        self.abort_response = None
        self.last_land_command = 0.0
        self.land_command_count = 0
        self.landed_started = None
        self.land_command_id = 100000

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(180.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.legacy_tf = tf.TransformListener()
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState)
        self.get_joint_properties = rospy.ServiceProxy(
            "/gazebo/get_joint_properties", GetJointProperties)
        self.list_controllers = rospy.ServiceProxy(
            "/controller_manager/list_controllers", ListControllers)
        self.abort_mission = rospy.ServiceProxy(
            "/m1_aerial_viewpoint_mission/abort", Trigger)

        self.phase_pub = rospy.Publisher("/m2/step3/phase", String, queue_size=10, latch=True)
        self.formal_pose_pub = rospy.Publisher(
            "/brick_pose", PoseStamped, queue_size=1, latch=True)
        self.zero_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=20)
        self.land_pub = rospy.Publisher(
            "/uav{}/prometheus/command".format(self.uav_id),
            UAVCommand, queue_size=10)
        self.cancel_publishers = [
            rospy.Publisher("/move_base/cancel", GoalID, queue_size=2),
            rospy.Publisher("/move_group/cancel", GoalID, queue_size=2),
            rospy.Publisher(
                "/arm_controller/follow_joint_trajectory/cancel",
                GoalID, queue_size=2),
            rospy.Publisher(
                "/gripper_controller/follow_joint_trajectory/cancel",
                GoalID, queue_size=2),
        ]

        self._subscribe()
        self._publish_phase("WAIT_RUNTIME")

    def _subscribe(self):
        subscriptions = (
            ("/uav1/camera/color/image_raw", Image, self._aerial_rgb_cb, 2),
            ("/uav1/camera/depth/image_raw", Image, self._aerial_depth_cb, 2),
            ("/camera/color/image_raw", Image, self._ground_rgb_cb, 2),
            ("/camera/depth/image_rect_raw", Image, self._ground_depth_cb, 2),
            ("/camera/color/camera_info", CameraInfo, self._color_info_cb, 2),
            ("/camera/depth/camera_info", CameraInfo, self._depth_info_cb, 2),
            ("/brick_rgbd_perception/points", PointCloud2, self._point_cb, 2),
            ("/brick_pose_estimator/pose_debug", PoseStamped,
             self._debug_pose_cb, 5),
            ("/m1_aerial_brick_pose/brick_pose", PoseStamped,
             self._m1_pose_cb, 20),
            ("/m1_aerial_brick_pose/quality_status", String,
             self._m1_quality_cb, 20),
            ("/ground_pick/known_brick_pose", PoseStamped,
             self._bridge_pose_cb, 20),
            ("/ground_pick/aerial_bridge/status", String,
             self._bridge_status_cb, 20),
            ("/m2/one_shot_relay/status", String, self._relay_cb, 50),
            ("/m2/shared_world_preflight/status", String,
             self._preflight_cb, 20),
            ("/m2/controller_handoff/status", String,
             self._controller_handoff_cb, 20),
            ("/m1/viewpoint_state", String, self._viewpoint_cb, 20),
            ("/bunker/approach_status", String, self._approach_status_cb, 20),
            ("/bunker/approach_pose", PoseStamped, self._approach_pose_cb, 2),
            ("/heading_gate/state", String, self._heading_cb, 20),
            ("/cmd_vel", Twist, self._command_cb, 20),
            ("/odom", Odometry, self._odom_cb, 20),
            ("/visual_pick/status", String, self._visual_status_cb, 20),
            ("/m2/refined_brick_pose", PoseStamped,
             self._refined_pose_cb, 5),
            ("/brick_pose", PoseStamped, self._official_pose_cb, 5),
            ("/joint_states", JointState, self._joint_cb, 5),
            ("/rosout_agg", Log, self._log_cb, 100),
            ("/uav{}/prometheus/state".format(self.uav_id),
             UAVState, self._uav_state_cb, 20),
        )
        self.subscribers = [
            rospy.Subscriber(topic, message, callback, queue_size=queue)
            for topic, message, callback, queue in subscriptions
        ]

    def _elapsed(self):
        return time.monotonic() - self.started_wall

    def _mark(self, name):
        self.timings.setdefault(name, self._elapsed())

    def _publish_phase(self, state, reason=""):
        payload = {
            "state": state,
            "reason": reason,
            "scenario_id": self.scenario.scenario_id,
            "ros_stamp_ns": int(rospy.Time.now().to_nsec()),
            "wall_elapsed": self._elapsed(),
            "source_key": _key_document(self.forwarded_key),
            "refine_epoch_ros_ns": self.machine.refine_epoch_ros_ns,
        }
        self.phase_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        self.phase_history.append(payload)
        rospy.loginfo("[M2_STEP3_PHASE] %s", json.dumps(payload, sort_keys=True))

    def _aerial_rgb_cb(self, message):
        if message.width > 0 and message.height > 0:
            with self.lock:
                self.aerial_rgb_frames += 1

    def _aerial_depth_cb(self, message):
        if message.width > 0 and message.height > 0:
            with self.lock:
                self.aerial_depth_frames += 1

    def _ground_rgb_cb(self, message):
        if (message.width > 0 and message.height > 0 and
                message.encoding in ("rgb8", "bgr8")):
            with self.lock:
                self.ground_rgb_frames += 1

    def _ground_depth_cb(self, message):
        if (message.width > 0 and message.height > 0 and
                message.encoding == "32FC1"):
            with self.lock:
                self.ground_depth_frames += 1

    def _color_info_cb(self, message):
        with self.lock:
            self.color_info = message

    def _depth_info_cb(self, message):
        with self.lock:
            self.depth_info = message

    def _point_cb(self, message):
        with self.lock:
            self.point_count = max(
                self.point_count, int(message.width) * int(message.height))

    def _debug_pose_cb(self, message):
        with self.lock:
            self.latest_debug_pose = _pose_document(message)

    def _m1_pose_cb(self, message):
        try:
            key = _message_key(message)
        except ValueError:
            return
        with self.lock:
            self.m1_poses[key] = message
            self._mark("m1_pose")

    def _m1_quality_cb(self, message):
        try:
            quality = parse_quality(message.data)
        except ValueError:
            return
        with self.lock:
            self.m1_quality[quality.key] = quality

    def _bridge_pose_cb(self, message):
        try:
            key = _message_key(message)
        except ValueError:
            return
        with self.lock:
            self.bridge_poses[key] = message
            self._mark("bridge_output")

    def _bridge_status_cb(self, message):
        try:
            publication = parse_bridge_publication(message.data)
        except ValueError:
            return
        with self.lock:
            self.bridge_status[publication.key] = publication

    def _relay_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        state = payload.get("state", "")
        with self.lock:
            self.relay_status = payload
            if not self.relay_history or self.relay_history[-1] != state:
                self.relay_history.append(state)
            self.relay_forwarded_count = int(payload.get(
                "forwarded_count", self.relay_forwarded_count))
            self.relay_ignored_count = int(payload.get(
                "ignored_count", self.relay_ignored_count))
            if state == "FORWARDED" and self.forwarded_key is None:
                try:
                    self.forwarded_key = measurement_key(
                        payload["measurement_stamp_secs"],
                        payload["measurement_stamp_nsecs"],
                        payload["source_seq"])
                except (KeyError, ValueError):
                    self._fail("AERIAL_ACQUIRE", "INVALID_RELAY_SOURCE_KEY")
                    return
                previous = self.machine.state
                self.machine.aerial_pose_forwarded(time.monotonic())
                self._mark("relay_forwarded")
                if previous != "NAVIGATING" and self.machine.state == "NAVIGATING":
                    self.navigation_initial_joints = {
                        name: self.latest_joints[name]
                        for name in ARM_JOINTS if name in self.latest_joints
                    }
                    self.navigation_joint_max_abs = 0.0
                    self._publish_phase("NAVIGATING")

    def _preflight_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        state = payload.get("state", "")
        with self.lock:
            self.preflight_status = payload
            if not self.preflight_history or self.preflight_history[-1] != state:
                self.preflight_history.append(state)
            if (state == "PREFLIGHT_FAILED" and
                    self.machine.state not in ("LANDING", "SUCCESS", "FAILED")):
                self._fail("AERIAL_ACQUIRE", payload.get("reason", state))

    def _viewpoint_cb(self, message):
        with self.lock:
            if not self.viewpoint_history or self.viewpoint_history[-1] != message.data:
                self.viewpoint_history.append(message.data)

    def _controller_handoff_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        state = payload.get("state", "")
        with self.lock:
            self.controller_handoff_status = payload
            if (not self.controller_handoff_history or
                    self.controller_handoff_history[-1] != state):
                self.controller_handoff_history.append(state)
            if state == "FAILED":
                stage = ("MANIPULATION_HANDOFF"
                         if self.machine.state == "MANIPULATION_HANDOFF"
                         else "STABLE_STOP")
                self._fail(stage, "CONTROLLER_HANDOFF_FAILED:{}".format(
                    payload.get("reason", "")))
                return
            if (state == "OBSERVATION_READY" and
                    self.controller_handoff_started and
                    self.machine.state == "STABLE_STOP"):
                actions = self.machine.stable_stop(
                    time.monotonic(), rospy.Time.now().to_nsec())
                if "REFINE_START" in actions:
                    self._mark("observation_handoff_ready")
                    self._publish_phase("REFINE_START")
            elif (state == "MANIPULATION_READY" and
                  self.machine.state == "MANIPULATION_HANDOFF" and
                  self.refined_pose is not None):
                actions = self.machine.manipulation_ready(time.monotonic())
                if "PICK_READY" in actions:
                    self._mark("manipulation_handoff_ready")
                    self._publish_phase("PICKING")
                    # This is the only formal handoff into frozen V0.2.  Its
                    # source can only be the post-navigation D435 gate output.
                    self.formal_pose_pub.publish(self.refined_pose)

    def _approach_pose_cb(self, message):
        with self.lock:
            self.approach_pose = message

    def _approach_status_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        state = payload.get("state", "")
        with self.lock:
            self.approach_payloads.append(payload)
            if not self.approach_history or self.approach_history[-1] != state:
                self.approach_history.append(state)
            if state == "ARRIVED" and self.machine.state == "NAVIGATING":
                self.machine.navigation_arrived(time.monotonic())
                self._mark("navigation_arrived")
                self._publish_phase("STABLE_STOP")
            elif state in ("NAVIGATION_FAILED", "REJECTED"):
                self._fail("NAVIGATING", "{}:{}".format(
                    state, payload.get("reason", "")))

    def _heading_cb(self, message):
        with self.lock:
            if not self.heading_history or self.heading_history[-1] != message.data:
                self.heading_history.append(message.data)

    def _command_cb(self, message):
        with self.lock:
            self.latest_command = (
                float(message.linear.x), float(message.angular.z))
            self.latest_command_at = time.monotonic()

    def _odom_cb(self, message):
        with self.lock:
            self.latest_odom_pose = (
                float(message.pose.pose.position.x),
                float(message.pose.pose.position.y),
                float(_yaw(message.pose.pose.orientation)),
            )
            self.latest_odom_twist = (
                float(message.twist.twist.linear.x),
                float(message.twist.twist.angular.z),
            )
            self.latest_odom_at = time.monotonic()

    def _visual_status_cb(self, message):
        with self.lock:
            self.visual_status = message.data
            if message.data == "POSE_PUBLISHED":
                self.progress.observe("POSE_PUBLISHED")
                self._mark("refine_pose_published")
            elif message.data.startswith("PERCEPTION_REJECTED:"):
                self._fail("REFINING", message.data)

    @staticmethod
    def _valid_ground_pose(message):
        quaternion = message.pose.orientation
        values = (
            message.header.stamp.to_sec(), message.pose.position.x,
            message.pose.position.y, message.pose.position.z,
            quaternion.x, quaternion.y, quaternion.z, quaternion.w,
        )
        norm = math.sqrt(sum(value * value for value in (
            quaternion.x, quaternion.y, quaternion.z, quaternion.w)))
        return bool(
            message.header.frame_id == "aubo_i5_base_link"
            and message.header.stamp.to_nsec() > 0
            and _finite(values) and 0.99 <= norm <= 1.01)

    def _refined_pose_cb(self, message):
        with self.lock:
            if self.machine.state != "REFINING":
                return
            if not self._valid_ground_pose(message):
                self._fail("REFINING", "INVALID_REFINED_POSE")
                return
            self.refined_pose = message
            actions = self.machine.refine_pose(
                time.monotonic(), int(message.header.stamp.to_nsec()))
            if "START_MANIPULATION_HANDOFF" in actions:
                self._mark("refined_pose_received")
                self._publish_phase("MANIPULATION_HANDOFF")
        self._capture_refine_error(message)

    def _official_pose_cb(self, message):
        with self.lock:
            self.official_pose_count += 1
            self.official_pose = message
            self.official_pose_valid = self._valid_ground_pose(message)
            if not self.official_pose_valid:
                self._fail("PICKING", "INVALID_FORMAL_BRICK_POSE")
            else:
                self._mark("official_refine_pose")

    def _joint_cb(self, message):
        with self.lock:
            self.joint_state_count += 1
            self.latest_joints = {
                name: float(position)
                for name, position in zip(message.name, message.position)
                if math.isfinite(float(position))
            }
            if (self.navigation_initial_joints and
                    self.machine.state in ("NAVIGATING", "STABLE_STOP")
                    and not self.controller_handoff_started):
                available = set(self.latest_joints).intersection(
                    self.navigation_initial_joints)
                if available:
                    drift = max(abs(
                        self.latest_joints[name]
                        - self.navigation_initial_joints[name])
                        for name in available)
                    self.navigation_joint_max_abs = max(
                        float(self.navigation_joint_max_abs or 0.0), drift)

    def _log_cb(self, message):
        text = message.msg
        with self.lock:
            if (message.name == "/brick_pose_gate" and
                    "observation pose verified" in text):
                self.observation_reached = True
                match = OBSERVATION_PATTERN.search(text)
                if match:
                    self.observation_joint_error = float(match.group(1))
                self._mark("observation_reached")
                return
            if message.name != "/brick_pick_node":
                return
            if "[MOVE_PREGRASP]" in text and "executing" in text:
                self.progress.observe("PLAN_EXECUTING")
                self._mark("plan_executing")
            if ("[VERIFY_GRASP]" in text and "attached" in text and
                    "[ERROR]" not in text):
                self.progress.observe("BRICK_ATTACHED")
                self._mark("brick_attached")
            if "[SUCCESS]" in text:
                self.progress.observe("PICK_SUCCESS")
                self.machine.pick_success(time.monotonic())
                self._mark("pick_success")
            elif "[ERROR]" in text:
                self._fail("PICKING", text)

    def _uav_state_cb(self, message):
        with self.lock:
            self.uav_state = message
            self.p450_ever_armed = self.p450_ever_armed or bool(message.armed)

    def _model_state(self, model_name):
        try:
            response = self.get_model_state(model_name, "world")
        except rospy.ServiceException:
            return None
        return _gazebo_pose_document(response) if response.success else None

    def _controllers(self):
        try:
            response = self.list_controllers()
        except rospy.ServiceException:
            return [], False
        controllers = [
            {"name": item.name, "state": item.state}
            for item in response.controller
        ]
        running = {item["name"] for item in controllers
                   if item["state"] == "running"}
        return sorted(controllers, key=lambda item: item["name"]), bool(
            REQUIRED_CONTROLLERS.issubset(running))

    def _runtime_ready(self):
        if self.machine.state != "WAIT_RUNTIME":
            return
        models = {
            key: self._model_state(name)
            for key, name in self.scenario.model_names.items()
        }
        controllers, ready = self._controllers()
        if not ready or any(value is None for value in models.values()):
            return
        self.controllers = controllers
        self.initial_models = models
        self.machine.runtime_ready(time.monotonic())
        self._mark("runtime_ready")
        self._publish_phase(
            "NAVIGATING" if self.machine.state == "NAVIGATING"
            else "AERIAL_ACQUIRE")

    def _stop_observation(self):
        now = time.monotonic()
        command = self.latest_command or (float("inf"), float("inf"))
        odom = self.latest_odom_twist or (float("inf"), float("inf"))
        command_fresh = (
            self.latest_command_at is not None
            and now - self.latest_command_at <= self.input_freshness)
        odom_fresh = (
            self.latest_odom_at is not None
            and now - self.latest_odom_at <= self.input_freshness)
        return self.stop_window.observe(
            now, command[0], command[1], odom[0],
            command_fresh, odom_fresh, odom_angular=odom[1])

    def _capture_refine_error(self, message):
        try:
            state = self.get_model_state(self.scenario.model_names["brick"], "world")
            if not state.success:
                return
            truth = PoseStamped()
            truth.header.frame_id = "world"
            truth.header.stamp = message.header.stamp
            truth.pose = state.pose
            self.legacy_tf.waitForTransform(
                "aubo_i5_base_link", "world", message.header.stamp,
                rospy.Duration(1.0))
            transformed = self.legacy_tf.transformPose(
                "aubo_i5_base_link", truth)
            estimate = _pose_values(message)
            actual = _pose_values(transformed)
            xy = math.hypot(estimate[0] - actual[0], estimate[1] - actual[1])
            z = abs(estimate[2] - actual[2])
            with self.lock:
                self.refine_pose_error = {
                    "xy": xy,
                    "z": z,
                    "position": math.hypot(xy, z),
                    "yaw": _yaw_error_pi(estimate[3], actual[3]),
                    "ground_truth": _pose_document(transformed),
                }
        except (rospy.ServiceException, rospy.ROSException, tf.Exception):
            return

    def _publish_zero(self):
        self.zero_pub.publish(Twist())

    def _cancel_motion(self):
        cancel = GoalID()
        for publisher in self.cancel_publishers:
            publisher.publish(cancel)

    def _publish_land(self):
        message = UAVCommand()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "ENU"
        message.Agent_CMD = UAVCommand.Land
        message.Control_Level = UAVCommand.DEFAULT_CONTROL
        self.land_command_id += 1
        message.Command_ID = self.land_command_id
        self.land_pub.publish(message)
        self.land_command_count += 1
        self.last_land_command = time.monotonic()

    def _start_landing(self):
        if self.landing_requested:
            return
        self.landing_requested = True
        try:
            rospy.wait_for_service(
                "/m1_aerial_viewpoint_mission/abort", timeout=1.0)
            response = self.abort_mission()
            self.abort_response = {
                "success": bool(response.success), "message": response.message}
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.abort_response = {"success": False, "message": str(error)}
        self._cancel_motion()
        self._publish_zero()
        self._publish_land()

    def _fail(self, stage, reason):
        if self.machine.terminal:
            return
        self.failure_detail = str(reason)
        actions = self.machine.fail(stage, reason, time.monotonic())
        if "FAIL_SAFE" in actions:
            self.failure_started = time.monotonic()
            self._publish_phase("FAILED", self.machine.failure)
            self._start_landing()

    def _landing_complete(self):
        if self.uav_state is None or not self.p450_ever_armed:
            self.landed_started = None
            return False
        model = self._model_state(self.scenario.model_names["p450"])
        stopped = bool(
            not self.uav_state.armed and model is not None
            and model["position"][2] <= self.landing_maximum_z
            and model["linear_speed"] <= self.landing_maximum_linear_speed)
        now = time.monotonic()
        if not stopped:
            self.landed_started = None
            return False
        if self.landed_started is None:
            self.landed_started = now
        return now - self.landed_started >= self.landing_settle_duration

    def _tick(self):
        now = time.monotonic()
        if self.machine.state == "WAIT_RUNTIME":
            self._runtime_ready()

        actions = self.machine.tick(now)
        if "FAIL_SAFE" in actions:
            self.failure_detail = self.machine.failure
            self.failure_started = now
            self._publish_phase("FAILED", self.machine.failure)
            self._start_landing()

        if self.machine.state == "STABLE_STOP" and self._stop_observation():
            if self.controller_handoff_started:
                return
            self.refine_bunker = self._model_state(
                self.scenario.model_names["bunker"])
            p450 = self._model_state(self.scenario.model_names["p450"])
            if self.refine_bunker is None or p450 is None:
                self._fail("STABLE_STOP", "P450_GROUND_CLEARANCE_UNAVAILABLE")
                return
            self.p450_ground_clearance_xy = math.hypot(
                p450["position"][0] - self.refine_bunker["position"][0],
                p450["position"][1] - self.refine_bunker["position"][1])
            if (self.p450_ground_clearance_xy <
                    self.p450_ground_minimum_clearance):
                self._fail("STABLE_STOP", "P450_GROUND_CLEARANCE")
                return
            if (set(self.navigation_initial_joints) != set(ARM_JOINTS) or
                    not all(name in self.latest_joints for name in ARM_JOINTS)):
                self._fail("STABLE_STOP", "NAVIGATION_ARM_JOINTS_MISSING")
                return
            self.navigation_terminal_joints = {
                name: self.latest_joints[name] for name in ARM_JOINTS
            }
            terminal_drift = max(abs(
                self.navigation_terminal_joints[name]
                - self.navigation_initial_joints[name])
                for name in ARM_JOINTS)
            self.navigation_joint_max_abs = max(
                float(self.navigation_joint_max_abs or 0.0), terminal_drift)
            if self.navigation_joint_max_abs > 0.05:
                self._fail("STABLE_STOP", "NAVIGATION_ARM_UNSTABLE")
                return
            self._mark("stable_stop")
            self.controller_handoff_started = True
            self._publish_phase("MANIPULATION_PREPARE")

        if (self.machine.state == "PICKING" and
                self.progress.manipulation_success):
            brick = self._model_state(self.scenario.model_names["brick"])
            initial = self.initial_models.get("brick")
            if brick is not None and initial is not None:
                lift = brick["position"][2] - initial["position"][2]
                actions = self.machine.lift_verified(now, lift)
                if "LAND" in actions:
                    self._mark("lift_verified")
                    self._publish_phase("LANDING")
                    self._start_landing()

        if self.machine.state in ("LANDING", "FAILED"):
            self._publish_zero()
            if now - self.last_land_command >= self.land_command_period:
                self._publish_land()

        if self.machine.state == "LANDING" and self._landing_complete():
            self.machine.p450_disarmed(now)
            self._mark("p450_landed")
            self._publish_phase("SUCCESS")

    def _camera_info(self):
        color = self.color_info
        depth = self.depth_info
        if color is None or depth is None:
            return False, {}
        color_k = tuple(float(value) for value in color.K)
        depth_k = tuple(float(value) for value in depth.K)
        valid = bool(
            color.width > 0 and color.height > 0
            and color.width == depth.width and color.height == depth.height
            and color.header.frame_id == "camera_color_optical_frame"
            and depth.header.frame_id == "camera_depth_optical_frame"
            and _finite(color_k + depth_k)
            and color.K[0] > 0.0 and color.K[4] > 0.0
            and all(abs(a - b) <= 1e-6 for a, b in zip(color_k, depth_k)))
        return valid, {
            "color_frame": color.header.frame_id,
            "depth_frame": depth.header.frame_id,
            "width": int(color.width), "height": int(color.height),
            "color_K": list(color_k), "depth_K": list(depth_k),
        }

    def _exact_source_evidence(self):
        result = {
            "source_key": _key_document(self.forwarded_key),
            "source_keys_match": False,
            "measurement_stamp_preserved": False,
        }
        key = self.forwarded_key
        if key is None:
            return result
        m1 = self.m1_poses.get(key)
        quality = self.m1_quality.get(key)
        bridge = self.bridge_poses.get(key)
        status = self.bridge_status.get(key)
        if any(item is None for item in (m1, quality, bridge, status)):
            return result
        keys = (_message_key(m1), quality.key, _message_key(bridge), status.key, key)
        result.update({
            "source_keys_match": len(set(keys)) == 1,
            "measurement_stamp_preserved": (
                m1.header.stamp == bridge.header.stamp
                and int(m1.header.seq) == int(bridge.header.seq)),
            "m1_pose": _pose_document(m1),
            "m1_quality": quality.payload,
            "bridge_output": _pose_document(bridge),
            "bridge_status": status.payload,
        })
        try:
            transform = self.tf_buffer.lookup_transform(
            "odom", "world", m1.header.stamp, rospy.Duration(1.0))
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            transform_yaw = _yaw(rotation)
            expected = transform_planar_pose(
                _pose_values(m1),
                (translation.x, translation.y, translation.z), transform_yaw)
            actual = _pose_values(bridge)
            result.update({
                "measurement_time_tf": {
                    "target": "odom", "source": "world",
                    "stamp_ns": int(m1.header.stamp.to_nsec()),
                    "translation": [translation.x, translation.y, translation.z],
                    "yaw": transform_yaw,
                },
                "tf_position_error": math.sqrt(sum(
                    (expected[index] - actual[index]) ** 2
                    for index in range(3))),
                "tf_yaw_error": abs(normalize_angle(expected[3] - actual[3])),
            })
        except tf2_ros.TransformException as error:
            result["measurement_time_tf_error"] = str(error)
        truth = self.initial_models.get("brick")
        if truth is not None:
            values = _pose_values(m1)
            xy = math.hypot(
                values[0] - truth["position"][0],
                values[1] - truth["position"][1])
            z = abs(values[2] - truth["position"][2])
            result["aerial_pose_error"] = {
                "xy": xy, "z": z, "position": math.hypot(xy, z),
                "yaw": _yaw_error_pi(values[3], truth["yaw"]),
            }
        return result

    def _build_result(self):
        self.final_models = {
            key: self._model_state(name)
            for key, name in self.scenario.model_names.items()
        }
        color_valid, camera_info = self._camera_info()
        controllers, controllers_ready = self._controllers()
        initial_brick = self.initial_models.get("brick")
        final_brick = self.final_models.get("brick")
        lift = 0.0
        if initial_brick is not None and final_brick is not None:
            lift = final_brick["position"][2] - initial_brick["position"][2]
        navigation_error = None
        if self.latest_odom_pose is not None and self.approach_pose is not None:
            approach = _pose_values(self.approach_pose)
            navigation_error = pose_error(
                self.latest_odom_pose, (approach[0], approach[1], approach[3]))
        manipulation_drift = None
        final_bunker = self.final_models.get("bunker")
        if self.refine_bunker is not None and final_bunker is not None:
            manipulation_drift = planar_pose_error(
                (self.refine_bunker["position"][0],
                 self.refine_bunker["position"][1], self.refine_bunker["yaw"]),
                (final_bunker["position"][0], final_bunker["position"][1],
                 final_bunker["yaw"]))
        result = {
            "scenario_id": self.scenario.scenario_id,
            "provenance": self.provenance,
            "success": False,
            "terminal_state": self.machine.state,
            "failure": self.machine.failure,
            "failure_detail": self.failure_detail,
            "state_history": list(self.machine.history),
            "phase_history": list(self.phase_history),
            "timings": dict(self.timings),
            "task_duration": self._elapsed(),
            "aerial_rgb_frames": self.aerial_rgb_frames,
            "aerial_depth_frames": self.aerial_depth_frames,
            "ground_rgb_frames": self.ground_rgb_frames,
            "ground_depth_frames": self.ground_depth_frames,
            "ground_camera_info_valid": color_valid,
            "ground_camera_info": camera_info,
            "ground_point_count": self.point_count,
            "ground_debug_pose": self.latest_debug_pose,
            "observation_reached": self.observation_reached,
            "observation_joint_error": self.observation_joint_error,
            "controller_handoff_started": self.controller_handoff_started,
            "controller_handoff_status": self.controller_handoff_status,
            "controller_handoff_history": list(self.controller_handoff_history),
            "joint_state_count": self.joint_state_count,
            "latest_joints": self.latest_joints,
            "navigation_initial_joints": self.navigation_initial_joints,
            "navigation_terminal_joints": self.navigation_terminal_joints,
            "navigation_joint_max_abs": self.navigation_joint_max_abs,
            "p450_ground_clearance_xy": self.p450_ground_clearance_xy,
            "p450_ground_minimum_clearance": (
                self.p450_ground_minimum_clearance),
            "visual_status": self.visual_status,
            "refined_pose": (
                _pose_document(self.refined_pose) if self.refined_pose else None),
            "official_pose_count": self.official_pose_count,
            "official_pose": (
                _pose_document(self.official_pose) if self.official_pose else None),
            "official_pose_valid": self.official_pose_valid,
            "refine_epoch_ros_ns": self.machine.refine_epoch_ros_ns,
            "refine_pose_is_new": bool(
                self.official_pose is not None
                and self.machine.refine_epoch_ros_ns is not None
                and self.official_pose.header.stamp.to_nsec()
                > self.machine.refine_epoch_ros_ns),
            "ground_refine_pose_error": self.refine_pose_error,
            "controllers": controllers,
            "controllers_ready": controllers_ready,
            "initial_models": self.initial_models,
            "refine_bunker": self.refine_bunker,
            "final_models": self.final_models,
            "approach_pose": (
                _pose_document(self.approach_pose) if self.approach_pose else None),
            "approach_history": list(self.approach_history),
            "approach_payloads": list(self.approach_payloads),
            "navigation_error": navigation_error,
            "stable_stop": self.stop_window.achieved_duration >= self.stop_duration,
            "stable_stop_duration": self.stop_window.achieved_duration,
            "final_command": self.latest_command,
            "final_odom_twist": self.latest_odom_twist,
            "bunker_manipulation_drift": manipulation_drift,
            "relay_forwarded_count": self.relay_forwarded_count,
            "relay_ignored_count": self.relay_ignored_count,
            "relay_history": list(self.relay_history),
            "relay_status": self.relay_status,
            "preflight_history": list(self.preflight_history),
            "preflight_status": self.preflight_status,
            "viewpoint_history": list(self.viewpoint_history),
            "heading_history": list(self.heading_history),
            "lift_distance": lift,
            "physical_lift_success": lift >= self.minimum_lift,
            "p450_ever_armed": self.p450_ever_armed,
            "p450_final_armed": (
                bool(self.uav_state.armed) if self.uav_state is not None else None),
            "p450_landed": self._landing_complete(),
            "land_command_count": self.land_command_count,
            "abort_response": self.abort_response,
        }
        result.update(self.progress.as_dict())
        result.update(self._exact_source_evidence())
        result["success"] = step3_acceptance_passed(
            result, self.minimum_lift)
        return result

    def _write_result(self):
        if self.result_written:
            return
        payload = self._build_result()
        self.result_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.result_file.with_name(
            self.result_file.name + ".tmp.{}".format(os.getpid()))
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, sort_keys=True)
            stream.write("\n")
        os.replace(str(temporary), str(self.result_file))
        self.result_written = True
        rospy.loginfo("[M2_STEP3_RESULT] %s", json.dumps(payload, sort_keys=True))
        return payload

    def run(self):
        try:
            for service in (
                    "/gazebo/get_model_state",
                    "/gazebo/get_joint_properties",
                    "/controller_manager/list_controllers"):
                rospy.wait_for_service(service, timeout=self.timeouts["WAIT_RUNTIME"])
            rate = rospy.Rate(20)
            while not rospy.is_shutdown():
                with self.lock:
                    self._tick()
                    if self.machine.state == "SUCCESS":
                        payload = self._write_result()
                        return 0 if payload.get("success") else 2
                    if self.machine.state == "FAILED":
                        failure_elapsed = time.monotonic() - self.failure_started
                        safe_to_finish = (
                            not self.p450_ever_armed or self._landing_complete()
                            or failure_elapsed >= self.failure_shutdown_duration)
                        if safe_to_finish:
                            self._write_result()
                            return 2
                rate.sleep()
        except (rospy.ROSException, rospy.ServiceException) as error:
            with self.lock:
                self._fail("WAIT_RUNTIME", str(error))
                self._write_result()
            return 2


def main():
    rospy.init_node("m2_step3_orchestrator")
    return M2Step3Orchestrator().run()


if __name__ == "__main__":
    raise SystemExit(main())
