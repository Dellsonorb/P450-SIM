#!/usr/bin/env python3
"""Record and enforce the single shared-world P450-to-BUNKER smoke."""

import json
import math
import os
import pathlib
import tempfile
import time

import rosnode
import rospy
import tf2_ros
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion

from aerial_ground_bridge.bridge_core import measurement_key, parse_quality
from aerial_ground_bridge.evidence import validate_provenance
from aerial_ground_bridge.one_shot import parse_bridge_publication
from aerial_ground_bridge.step2_metrics import (
    StopWindow,
    acceptance_passed,
    normalize_angle,
    pose_error,
    transform_planar_pose,
)


def _yaw(orientation):
    return euler_from_quaternion((orientation.x, orientation.y,
                                 orientation.z, orientation.w))[2]


def _pose_values(message):
    return (message.pose.position.x, message.pose.position.y,
            message.pose.position.z, _yaw(message.pose.orientation))


def _pose_dict(message):
    values = _pose_values(message)
    return {
        "frame_id": message.header.frame_id,
        "stamp_secs": int(message.header.stamp.secs),
        "stamp_nsecs": int(message.header.stamp.nsecs),
        "seq": int(message.header.seq),
        "x": values[0], "y": values[1], "z": values[2], "yaw": values[3],
    }


def _key_from_pose(message):
    return measurement_key(
        int(message.header.stamp.secs), int(message.header.stamp.nsecs),
        int(message.header.seq))


def _key_dict(key):
    return {"secs": key.secs, "nsecs": key.nsecs, "seq": key.seq}


class M2Step2SmokeMonitor:
    def __init__(self):
        self.output_file = pathlib.Path(rospy.get_param("~output_file"))
        provenance_file = pathlib.Path(rospy.get_param("~provenance_file"))
        with provenance_file.open("r", encoding="utf-8") as stream:
            self.provenance = validate_provenance(json.load(stream))
        self.timeout = float(rospy.get_param("~timeout", 150.0))
        self.xy_tolerance = float(rospy.get_param("~goal_xy_tolerance", 0.08))
        self.yaw_tolerance = float(rospy.get_param("~goal_yaw_tolerance", 0.08))
        self.tf_tolerance = float(rospy.get_param("~tf_tolerance", 1e-5))
        self.stop_duration = float(rospy.get_param("~stop_duration", 1.0))
        self.input_freshness = float(rospy.get_param("~input_freshness", 0.25))
        self.started_wall = time.time()
        self.stage_wall = {}
        self.rgb_frames = 0
        self.depth_frames = 0
        self.m1_poses = {}
        self.m1_quality = {}
        self.bridge_poses = {}
        self.bridge_status = {}
        self.forwarded_key = None
        self.relay_armed_at_ns = None
        self.relay_forwarded_status = None
        self.relay_forwarded_count = 0
        self.relay_ignored_count = 0
        self.relay_history = []
        self.relay_event_counts = {}
        self.first_ignored_key = None
        self.last_ignored_key = None
        self.calibration_status = None
        self.approach_pose = None
        self.approach_status_history = []
        self.approach_status_payloads = []
        self.preflight_state = "UNSEEN"
        self.preflight_payloads = []
        self.viewpoint_history = []
        self.heading_gate_history = []
        self.latest_command = None
        self.latest_command_at = None
        self.latest_odom_twist = None
        self.latest_odom_pose = None
        self.latest_odom_at = None
        self.arrived = False
        self.failure = None
        self.stop_window = StopWindow(
            self.stop_duration, 0.01, 0.02, 0.15)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(60.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState)

        rospy.Subscriber("/uav1/camera/color/image_raw", Image,
                         self._rgb_cb, queue_size=1)
        rospy.Subscriber("/uav1/camera/depth/image_raw", Image,
                         self._depth_cb, queue_size=1)
        rospy.Subscriber("/m1_aerial_brick_pose/brick_pose", PoseStamped,
                         self._m1_pose_cb, queue_size=20)
        rospy.Subscriber("/m1_aerial_brick_pose/quality_status", String,
                         self._quality_cb, queue_size=20)
        rospy.Subscriber("/ground_pick/known_brick_pose", PoseStamped,
                         self._bridge_pose_cb, queue_size=20)
        rospy.Subscriber("/ground_pick/aerial_bridge/status", String,
                         self._bridge_status_cb, queue_size=20)
        rospy.Subscriber("/ground_pick/aerial_bridge/calibration_status", String,
                         self._calibration_cb, queue_size=1)
        rospy.Subscriber("/m2/one_shot_relay/status", String,
                         self._relay_cb, queue_size=50)
        rospy.Subscriber("/bunker/approach_pose", PoseStamped,
                         self._approach_pose_cb, queue_size=1)
        rospy.Subscriber("/bunker/approach_status", String,
                         self._approach_status_cb, queue_size=20)
        rospy.Subscriber("/m2/shared_world_preflight/status", String,
                         self._preflight_cb, queue_size=20)
        rospy.Subscriber("/m1/viewpoint_state", String,
                         self._viewpoint_cb, queue_size=20)
        rospy.Subscriber("/heading_gate/state", String,
                         self._heading_cb, queue_size=20)
        rospy.Subscriber("/cmd_vel", Twist, self._command_cb, queue_size=20)
        rospy.Subscriber("/odom", Odometry, self._odom_cb, queue_size=20)

    def _mark(self, name):
        self.stage_wall.setdefault(name, time.time())

    def _rgb_cb(self, _message):
        self.rgb_frames += 1

    def _depth_cb(self, _message):
        self.depth_frames += 1

    def _m1_pose_cb(self, message):
        try:
            key = _key_from_pose(message)
        except ValueError:
            return
        self.m1_poses[key] = message
        self._mark("m1_pose")

    def _quality_cb(self, message):
        try:
            record = parse_quality(message.data)
        except ValueError:
            return
        self.m1_quality[record.key] = record

    def _bridge_pose_cb(self, message):
        try:
            key = _key_from_pose(message)
        except ValueError:
            return
        self.bridge_poses[key] = message
        self._mark("bridge_output")

    def _bridge_status_cb(self, message):
        try:
            publication = parse_bridge_publication(message.data)
        except ValueError:
            return
        self.bridge_status[publication.key] = publication

    def _calibration_cb(self, message):
        try:
            self.calibration_status = json.loads(message.data)
        except ValueError:
            pass

    def _relay_cb(self, message):
        try:
            payload = json.loads(message.data)
        except ValueError:
            return
        state = payload.get("state", "")
        self.relay_event_counts[state] = self.relay_event_counts.get(state, 0) + 1
        if state not in self.relay_history:
            self.relay_history.append(state)
        self.relay_forwarded_count = int(payload.get(
            "forwarded_count", self.relay_forwarded_count))
        self.relay_ignored_count = int(payload.get(
            "ignored_count", self.relay_ignored_count))
        if state == "ARMED":
            self.relay_armed_at_ns = int(payload["armed_at_ns"])
        elif state == "FORWARDED":
            self.forwarded_key = measurement_key(
                payload["measurement_stamp_secs"],
                payload["measurement_stamp_nsecs"], payload["source_seq"])
            self.relay_forwarded_status = dict(payload)
            self._mark("relay_forwarded")
        elif state == "DUPLICATE_IGNORED":
            ignored_key = {
                "measurement_stamp_secs": payload["measurement_stamp_secs"],
                "measurement_stamp_nsecs": payload["measurement_stamp_nsecs"],
                "source_seq": payload["source_seq"],
            }
            if self.first_ignored_key is None:
                self.first_ignored_key = ignored_key
            self.last_ignored_key = ignored_key

    def _approach_pose_cb(self, message):
        self.approach_pose = message

    def _approach_status_cb(self, message):
        try:
            payload = json.loads(message.data)
        except ValueError:
            return
        state = payload.get("state", "")
        self.approach_status_payloads.append(payload)
        if not self.approach_status_history or self.approach_status_history[-1] != state:
            self.approach_status_history.append(state)
        if state == "APPROACH_GENERATED":
            self._mark("approach_generated")
        elif state == "NAVIGATING":
            self._mark("navigation_started")
        elif state == "ARRIVED":
            self.arrived = True
            self._mark("arrived")
        elif state in ("NAVIGATION_FAILED", "REJECTED"):
            self.failure = "APPROACH_{}:{}".format(
                state, payload.get("reason", ""))

    def _preflight_cb(self, message):
        try:
            payload = json.loads(message.data)
        except ValueError:
            return
        self.preflight_payloads.append(payload)
        self.preflight_state = payload.get("state", "")
        if self.preflight_state == "SAMPLING_RELEASED":
            self._mark("sampling_released")
        elif self.preflight_state == "PREFLIGHT_FAILED":
            self.failure = "PREFLIGHT_FAILED:{}".format(payload.get("reason", ""))

    def _viewpoint_cb(self, message):
        if not self.viewpoint_history or self.viewpoint_history[-1] != message.data:
            self.viewpoint_history.append(message.data)

    def _heading_cb(self, message):
        if not self.heading_gate_history or self.heading_gate_history[-1] != message.data:
            self.heading_gate_history.append(message.data)

    def _command_cb(self, message):
        self.latest_command = (message.linear.x, message.angular.z)
        self.latest_command_at = time.time()

    def _odom_cb(self, message):
        self.latest_odom_twist = (
            message.twist.twist.linear.x, message.twist.twist.angular.z)
        self.latest_odom_pose = (
            message.pose.pose.position.x, message.pose.pose.position.y,
            _yaw(message.pose.pose.orientation))
        self.latest_odom_at = time.time()

    def _stop_observation(self):
        now = time.time()
        command = self.latest_command or (float("inf"), float("inf"))
        odom = self.latest_odom_twist or (float("inf"), float("inf"))
        command_fresh = (self.latest_command_at is not None and
                         now - self.latest_command_at <= self.input_freshness)
        odom_fresh = (self.latest_odom_at is not None and
                      now - self.latest_odom_at <= self.input_freshness)
        return self.stop_window.observe(
            now, command[0], command[1], odom[0],
            command_fresh, odom_fresh, odom_angular=odom[1])

    def _forbidden_nodes(self):
        forbidden_tokens = (
            "move_group", "brick_pick", "ground_pick_orchestrator",
            "refine", "brick_rgbd", "initial_discovery")
        return sorted(name for name in rosnode.get_node_names()
                      if any(token in name.lower() for token in forbidden_tokens))

    def _gazebo_pose(self, model):
        result = self.get_model_state(model, "world")
        if not result.success:
            raise RuntimeError("Gazebo model unavailable: {}".format(model))
        return (result.pose.position.x, result.pose.position.y,
                result.pose.position.z, _yaw(result.pose.orientation))

    def _build_result(self):
        if self.forwarded_key is None:
            raise RuntimeError("forwarded source key missing")
        if self.relay_armed_at_ns is None or self.relay_forwarded_status is None:
            raise RuntimeError("relay arm/forward audit is incomplete")
        key = self.forwarded_key
        m1 = self.m1_poses.get(key)
        quality = self.m1_quality.get(key)
        bridge = self.bridge_poses.get(key)
        bridge_status = self.bridge_status.get(key)
        if any(item is None for item in (m1, quality, bridge, bridge_status)):
            raise RuntimeError("exact-key evidence set is incomplete")
        transform = self.tf_buffer.lookup_transform(
            "odom", "world", m1.header.stamp, rospy.Duration(1.0))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        transform_yaw = _yaw(rotation)
        expected = transform_planar_pose(
            _pose_values(m1),
            (translation.x, translation.y, translation.z), transform_yaw)
        actual_bridge = _pose_values(bridge)
        tf_position_error = math.sqrt(sum(
            (expected[index] - actual_bridge[index]) ** 2 for index in range(3)))
        tf_yaw_error = abs(normalize_angle(expected[3] - actual_bridge[3]))
        bunker = self._gazebo_pose("bunker_aubo")
        brick = self._gazebo_pose("brick")
        if self.approach_pose is None:
            raise RuntimeError("Approach pose missing")
        approach = _pose_values(self.approach_pose)
        errors = pose_error((bunker[0], bunker[1], bunker[3]),
                            (approach[0], approach[1], approach[3]))
        keys = (
            _key_from_pose(m1), quality.key, _key_from_pose(bridge),
            bridge_status.key, key)
        result = {
            "scenario_id": "front_clear_3m",
            "provenance": self.provenance,
            "success": False,
            "failure": self.failure or "",
            "source_key": _key_dict(key),
            "source_keys_match": len(set(keys)) == 1,
            "measurement_stamp_preserved": (
                m1.header.stamp == bridge.header.stamp and
                int(m1.header.seq) == int(bridge.header.seq)),
            "relay_armed_at_ns": self.relay_armed_at_ns,
            "armed_before_measurement": self.relay_armed_at_ns < (
                key.secs * 1000000000 + key.nsecs),
            "m1_pose": _pose_dict(m1),
            "m1_quality": quality.payload,
            "bridge_output": _pose_dict(bridge),
            "bridge_status": bridge_status.payload,
            "calibration_status": self.calibration_status,
            "measurement_time_tf": {
                "target": "odom", "source": "world",
                "stamp_secs": key.secs, "stamp_nsecs": key.nsecs,
                "translation": [translation.x, translation.y, translation.z],
                "yaw": transform_yaw,
            },
            "tf_expected_output": {
                "x": expected[0], "y": expected[1], "z": expected[2],
                "yaw": expected[3]},
            "tf_position_error": tf_position_error,
            "tf_yaw_error": tf_yaw_error,
            "relay_forwarded_count": self.relay_forwarded_count,
            "relay_ignored_count": self.relay_ignored_count,
            "relay_forwarded_status": self.relay_forwarded_status,
            "relay_event_counts": self.relay_event_counts,
            "relay_history": self.relay_history,
            "relay_first_ignored_key": self.first_ignored_key,
            "relay_last_ignored_key": self.last_ignored_key,
            "approach_pose": _pose_dict(self.approach_pose),
            "approach_status_history": self.approach_status_history,
            "approach_status_payloads": self.approach_status_payloads,
            "bunker_final_world": {
                "x": bunker[0], "y": bunker[1], "z": bunker[2], "yaw": bunker[3]},
            "bunker_final_odom": {
                "x": self.latest_odom_pose[0], "y": self.latest_odom_pose[1],
                "yaw": self.latest_odom_pose[2]},
            "brick_world": {
                "x": brick[0], "y": brick[1], "z": brick[2], "yaw": brick[3]},
            "goal_xy_error": errors["xy"],
            "goal_yaw_error": errors["yaw"],
            "stable_stop": self.stop_window.achieved_duration >= self.stop_duration,
            "stable_stop_duration": self.stop_window.achieved_duration,
            "final_command": self.latest_command,
            "final_odom_twist": self.latest_odom_twist,
            "rgb_frames": self.rgb_frames,
            "depth_frames": self.depth_frames,
            "preflight_state": self.preflight_state,
            "preflight_payloads": self.preflight_payloads,
            "viewpoint_history": self.viewpoint_history,
            "heading_gate_history": self.heading_gate_history,
            "forbidden_nodes": self._forbidden_nodes(),
            "timings": {
                name: stamp - self.started_wall for name, stamp in self.stage_wall.items()},
            "task_duration": time.time() - self.started_wall,
        }
        result["success"] = acceptance_passed(
            result, self.xy_tolerance, self.yaw_tolerance,
            self.tf_tolerance, self.stop_duration)
        if not result["success"] and not result["failure"]:
            result["failure"] = "ACCEPTANCE_CONDITION_FAILED"
        return result

    def _write(self, result):
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=str(self.output_file.parent),
                delete=False) as stream:
            json.dump(result, stream, indent=2, sort_keys=True)
            stream.write("\n")
            temporary = stream.name
        os.replace(temporary, str(self.output_file))
        rospy.loginfo("[M2_STEP2_RESULT] %s", json.dumps(result, sort_keys=True))

    def run(self):
        deadline = time.time() + self.timeout
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and time.time() < deadline:
            if self.failure:
                break
            if self.arrived and self._stop_observation():
                self._mark("stable_stop")
                break
            rate.sleep()
        if not self.arrived and self.failure is None:
            self.failure = "TIMEOUT_BEFORE_ARRIVAL"
        try:
            rospy.wait_for_service("/gazebo/get_model_state", timeout=2.0)
            result = self._build_result()
        except Exception as error:
            result = {
                "scenario_id": "front_clear_3m", "success": False,
                "failure": self.failure or "EVIDENCE_ERROR:{}".format(error),
                "rgb_frames": self.rgb_frames, "depth_frames": self.depth_frames,
                "relay_forwarded_count": self.relay_forwarded_count,
                "relay_ignored_count": self.relay_ignored_count,
                "approach_status_history": self.approach_status_history,
                "preflight_state": self.preflight_state,
                "task_duration": time.time() - self.started_wall,
            }
        self._write(result)
        return 0 if result.get("success") else 1


if __name__ == "__main__":
    rospy.init_node("m2_step2_smoke_monitor")
    raise SystemExit(M2Step2SmokeMonitor().run())
