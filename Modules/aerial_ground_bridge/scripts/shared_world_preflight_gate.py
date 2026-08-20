#!/usr/bin/env python3
"""Arm M2 before flight and gate M1 sampling on actual shared-world visibility."""

import json
import math
import threading
import time

import numpy as np
import rospy
import tf2_ros
from gazebo_msgs.srv import GetModelState
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf.transformations import quaternion_matrix

from aerial_ground_bridge.preflight import (
    PreflightError,
    check_initial_geometry,
    check_optical_visibility,
    load_scenario,
)


class SharedWorldPreflightGate:
    def __init__(self):
        self.scenario = load_scenario(rospy.get_param("~scenario_file"))
        self.uav_id = int(rospy.get_param("~uav_id", 1))
        self.timeout = float(rospy.get_param("~timeout", 45.0))
        self.auto_start = bool(rospy.get_param("~auto_start", True))
        self.lock = threading.RLock()
        self.relay_armed = False
        self.started = False
        self.failed = False
        self.sampling_released = False
        self.camera_info = None
        self.relay_state = "UNSEEN"
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState)
        # Ordering is a safety contract: arm is called and observed before start.
        self.arm_relay = rospy.ServiceProxy("/m2/one_shot_relay/arm", Trigger)
        self.start_mission = rospy.ServiceProxy(
            "/m1_aerial_viewpoint_mission/start", Trigger)
        self.state_pub = rospy.Publisher(
            "/m1/viewpoint_state", String, queue_size=10, latch=True)
        self.status_pub = rospy.Publisher(
            "/m2/shared_world_preflight/status", String,
            queue_size=20, latch=True)
        rospy.Subscriber(
            "/m2/raw_viewpoint_state", String,
            self._raw_state_cb, queue_size=20)
        rospy.Subscriber(
            "/m2/one_shot_relay/status", String,
            self._relay_cb, queue_size=20)
        rospy.Subscriber(
            self.scenario.camera.get(
                "info_topic", "/uav1/camera/color/camera_info"),
            CameraInfo, self._camera_cb, queue_size=1)
        self._publish("WAITING_FOR_SYSTEM")
        if self.auto_start:
            worker = threading.Thread(target=self._coordinate_start)
            worker.daemon = True
            worker.start()

    def _publish(self, state, reason="", **details):
        payload = {
            "state": state,
            "reason": reason,
            "scenario_id": self.scenario.scenario_id,
            "relay_armed": self.relay_armed,
            "status_ros_time": rospy.Time.now().to_sec(),
        }
        payload.update(details)
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[M2_PREFLIGHT] %s", json.dumps(payload, sort_keys=True))

    def _fail(self, reason, detail=""):
        with self.lock:
            if self.failed:
                return
            self.failed = True
        self._publish("PREFLIGHT_FAILED", reason, detail=detail)

    def _relay_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.relay_state = payload.get("state", "")
            # ARMED is a one-way safety latch for this one-shot launch.  Audit
            # events (WAITING_FOR_PAIR, timeout rejection, duplicate ignore)
            # must not retroactively authorize M1 before arm, nor revoke an arm
            # that was already observed before the mission start service call.
            if self.relay_state in ("ARMED", "FORWARDED"):
                self.relay_armed = True

    def _camera_cb(self, message):
        with self.lock:
            self.camera_info = message

    @staticmethod
    def _pose_tuple(result):
        orientation = result.pose.orientation
        quaternion = (orientation.x, orientation.y,
                      orientation.z, orientation.w)
        # Only position is used by the preflight geometry; yaw remains audit data.
        yaw = math.atan2(
            2.0 * (quaternion[3] * quaternion[2] +
                   quaternion[0] * quaternion[1]),
            1.0 - 2.0 * (quaternion[1] ** 2 + quaternion[2] ** 2))
        return (result.pose.position.x, result.pose.position.y,
                result.pose.position.z, yaw)

    def _model_pose(self, name):
        result = self.get_model_state(name, "world")
        if not result.success:
            raise PreflightError("MODEL_MISSING:{}".format(name))
        return self._pose_tuple(result)

    def _wait_model_pose(self, name):
        deadline = time.time() + self.timeout
        while not rospy.is_shutdown() and time.time() < deadline:
            try:
                result = self.get_model_state(name, "world")
                if result.success:
                    return self._pose_tuple(result)
            except rospy.ServiceException:
                pass
            rospy.rostime.wallsleep(0.05)
        raise PreflightError("MODEL_WAIT_TIMEOUT:{}".format(name))

    def _initial_geometry(self):
        names = self.scenario.model_names
        return check_initial_geometry(
            self.scenario,
            self._wait_model_pose(names["bunker"]),
            self._wait_model_pose(names["brick"]),
            self._wait_model_pose(names["p450"]),
        )

    def _coordinate_start(self):
        try:
            rospy.wait_for_service("/gazebo/get_model_state", timeout=self.timeout)
            geometry = self._initial_geometry()
            # The relay MUST be ARMED before the M1 mission can produce sampling.
            rospy.wait_for_service("/m2/one_shot_relay/arm", timeout=self.timeout)
            arm_response = self.arm_relay()
            if not arm_response.success:
                raise PreflightError("RELAY_ARM_FAILED:{}".format(arm_response.message))
            deadline = rospy.Time.now() + rospy.Duration(self.timeout)
            while not rospy.is_shutdown() and rospy.Time.now() < deadline:
                with self.lock:
                    if self.relay_armed:
                        break
                rospy.rostime.wallsleep(0.05)
            if not self.relay_armed:
                raise PreflightError("RELAY_ARM_STATUS_TIMEOUT")
            rospy.wait_for_service(
                "/m1_aerial_viewpoint_mission/start", timeout=self.timeout)
            start_response = self.start_mission()
            if not start_response.success:
                raise PreflightError("MISSION_START_FAILED:{}".format(
                    start_response.message))
            with self.lock:
                self.started = True
            self._publish("MISSION_STARTED", geometry=geometry)
        except (PreflightError, rospy.ROSException, rospy.ServiceException) as error:
            self._fail("STARTUP_REJECTED", str(error))

    def _brick_in_optical_frame(self):
        names = self.scenario.model_names
        brick = self._model_pose(names["brick"])
        optical = self.scenario.camera["optical_frame"]
        transform = self.tf_buffer.lookup_transform(
            optical, "world", rospy.Time(0), rospy.Duration(0.5))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        matrix = quaternion_matrix(
            (rotation.x, rotation.y, rotation.z, rotation.w))
        matrix[:3, 3] = [translation.x, translation.y, translation.z]
        point = matrix.dot(np.array([brick[0], brick[1], brick[2], 1.0]))
        return tuple(float(value) for value in point[:3])

    def _release_sampling(self, message):
        with self.lock:
            if not self.relay_armed:
                raise PreflightError("RELAY_NOT_ARMED")
            camera_info = self.camera_info
        if camera_info is None:
            raise PreflightError("CAMERA_INFO_MISSING")
        p450_world_pose = self._model_pose(
            self.scenario.model_names["p450"])
        point = self._brick_in_optical_frame()
        visibility = check_optical_visibility(
            point, camera_info.K, camera_info.width, camera_info.height,
            self.scenario.camera["pixel_margin"],
            self.scenario.camera["min_depth"],
            self.scenario.camera["max_depth"],
        )
        with self.lock:
            if self.sampling_released:
                return
            self.sampling_released = True
        self.state_pub.publish(message)
        self._publish(
            "SAMPLING_RELEASED", visibility=visibility,
            p450_world_pose=p450_world_pose,
            commanded_local_pose=self.scenario.viewpoint_command,
            expected_world_pose=self.scenario.viewpoint,
        )

    def _raw_state_cb(self, message):
        if self.failed:
            return
        if message.data.startswith("SAMPLING:"):
            try:
                self._release_sampling(message)
            except (PreflightError, tf2_ros.TransformException,
                    rospy.ServiceException) as error:
                self._fail("VISIBILITY_REJECTED", str(error))
            return
        self.state_pub.publish(message)
        if message.data.startswith("FAILED:"):
            self._fail("M1_MISSION_FAILED", message.data)


if __name__ == "__main__":
    rospy.init_node("m2_shared_world_preflight_gate")
    SharedWorldPreflightGate()
    rospy.spin()
