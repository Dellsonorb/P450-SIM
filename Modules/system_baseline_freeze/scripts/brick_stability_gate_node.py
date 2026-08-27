#!/usr/bin/env python3
"""Read-only Gazebo monitor for the dynamic side-up Brick placement."""

import json
import math
import threading

import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String
from std_srvs.srv import Trigger
from std_srvs.srv import TriggerResponse
from tf.transformations import euler_from_quaternion

from system_baseline_freeze.stability import (
    BrickObservation,
    BrickStabilityConfig,
    BrickStabilityGate,
)


class BrickStabilityGateNode:
    def __init__(self):
        self.model_name = str(rospy.get_param("~model_name", "brick"))
        self.config = BrickStabilityConfig(
            expected_x=float(rospy.get_param("~expected_x")),
            expected_y=float(rospy.get_param("~expected_y")),
            expected_z=float(rospy.get_param("~expected_z", 0.0575)),
            expected_yaw=float(rospy.get_param("~expected_yaw", 0.0)),
            max_xy_error=float(rospy.get_param("~max_xy_error", 0.008)),
            max_height_error=float(rospy.get_param(
                "~max_height_error", 0.003)),
            max_tilt=float(rospy.get_param("~max_tilt", math.radians(3.0))),
            max_yaw_error=float(rospy.get_param(
                "~max_yaw_error", math.radians(4.0))),
            max_linear_speed=float(rospy.get_param(
                "~max_linear_speed", 0.005)),
            max_angular_speed=float(rospy.get_param(
                "~max_angular_speed", 0.03)),
            settle_duration=float(rospy.get_param("~settle_duration", 2.0)),
            max_update_age=float(rospy.get_param("~max_update_age", 0.25)),
        )
        self.status_period = float(rospy.get_param("~status_period", 0.10))
        self.gate = BrickStabilityGate(self.config)
        self.lock = threading.RLock()
        self.last_publish_ros = None
        self.t0_latched = False
        self.status_pub = rospy.Publisher(
            "/baseline/brick_stability/status", String,
            queue_size=1, latch=True)
        self.model_subscriber = rospy.Subscriber(
            "/gazebo/model_states", ModelStates,
            self._models_cb, queue_size=3)
        self.mark_t0_service = rospy.Service(
            "/baseline/brick_stability/mark_t0", Trigger,
            self._mark_t0_cb)
        self.timer = rospy.Timer(
            rospy.Duration(max(0.02, self.config.max_update_age * 0.4)),
            self._timer_cb)
        self._publish(self.gate.poll(rospy.Time.now().to_sec()), force=True)

    def _publish(self, result, force=False):
        now = rospy.Time.now().to_sec()
        if (not force and self.last_publish_ros is not None and
                now - self.last_publish_ros < self.status_period):
            return
        payload = dict(result.audit)
        payload.update({
            "state": result.state,
            "reason": result.reason,
            "model_name": self.model_name,
            "ros_time": now,
            "write_interfaces": [],
        })
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        self.last_publish_ros = now
        return payload

    def _models_cb(self, message):
        now = rospy.Time.now().to_sec()
        with self.lock:
            if self.t0_latched:
                return
            try:
                index = message.name.index(self.model_name)
            except ValueError:
                self._publish(self.gate.missing(now), force=True)
                return
            pose = message.pose[index]
            twist = message.twist[index]
            quaternion = pose.orientation
            roll, pitch, yaw = euler_from_quaternion((
                quaternion.x, quaternion.y, quaternion.z, quaternion.w))
            observation = BrickObservation(
                stamp=now,
                x=pose.position.x,
                y=pose.position.y,
                z=pose.position.z,
                roll=roll,
                pitch=pitch,
                yaw=yaw,
                linear_speed=math.sqrt(
                    twist.linear.x ** 2 + twist.linear.y ** 2 +
                    twist.linear.z ** 2),
                angular_speed=math.sqrt(
                    twist.angular.x ** 2 + twist.angular.y ** 2 +
                    twist.angular.z ** 2),
            )
            result = self.gate.observe(observation, now)
            self._publish(result, force=result.state == "FAILED")

    def _timer_cb(self, _event):
        with self.lock:
            if self.t0_latched:
                return
            result = self.gate.poll(rospy.Time.now().to_sec())
            self._publish(result, force=result.state == "FAILED")

    def _mark_t0_cb(self, _request):
        with self.lock:
            if self.t0_latched:
                return TriggerResponse(success=True, message="T0_ALREADY_LATCHED")
            result = self.gate.mark_t0(rospy.Time.now().to_sec())
            if result.state != "COMPLETE":
                self._publish(result, force=True)
                return TriggerResponse(
                    success=False,
                    message="BRICK_STABILITY_NOT_READY:" + result.reason)
            self.t0_latched = True
            self.model_subscriber.unregister()
            self.timer.shutdown()
            self._publish(result, force=True)
            return TriggerResponse(success=True, message="T0_LATCHED")


if __name__ == "__main__":
    rospy.init_node("brick_stability_gate")
    BrickStabilityGateNode()
    rospy.spin()
