#!/usr/bin/env python3
"""Reuse the calibrated P450 LiDAR TF or publish the M5 fallback once."""

import json
import math
import time

from geometry_msgs.msg import TransformStamped
import rospy
from std_msgs.msg import String
import tf2_ros

from aerial_traversability.validation import (
    compose_rigid_transforms,
    extrinsic_error,
    normalize_frame,
)


def quaternion_from_rpy(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class ConditionalLidarTfNode:
    def __init__(self):
        self.source_parent = normalize_frame(
            rospy.get_param("~source_parent_frame", "uav1/base_link")
        )
        self.parent = normalize_frame(
            rospy.get_param("~parent_frame", "uav1/base_link_gt")
        )
        self.child = normalize_frame(
            rospy.get_param("~child_frame", "uav1/lidar_link")
        )
        self.translation = tuple(
            float(value)
            for value in rospy.get_param("~translation", [0.13, 0.0, 0.23])
        )
        self.rpy = tuple(
            float(value)
            for value in rospy.get_param("~rpy", [0.0, 0.35, 0.0])
        )
        self.sensor_translation = tuple(
            float(value)
            for value in rospy.get_param("~sensor_translation", [0.0, 0.0, 0.0])
        )
        self.sensor_rpy = tuple(
            float(value)
            for value in rospy.get_param("~sensor_rpy", [0.0, 0.0, 0.0])
        )
        self.reuse_wait = float(rospy.get_param("~reuse_wait", 3.0))
        self.translation_tolerance = float(
            rospy.get_param("~translation_tolerance", 0.02)
        )
        self.rotation_tolerance = float(
            rospy.get_param("~rotation_tolerance", 0.02)
        )
        if (
            len(self.translation) != 3
            or len(self.rpy) != 3
            or len(self.sensor_translation) != 3
            or len(self.sensor_rpy) != 3
        ):
            raise ValueError("LiDAR extrinsic must contain translation and RPY triples")
        self.status_publisher = rospy.Publisher(
            "/m5/lidar_tf_status", String, queue_size=1, latch=True
        )
        self.buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster()
        self._select_source()

    def _publish_status(
        self, state, transform=None, source_transform=None, errors=None, reason=None
    ):
        payload = {
            "state": state,
            "source_parent": self.source_parent,
            "parent": self.parent,
            "child": self.child,
            "reuse_wait": self.reuse_wait,
            "sensor_translation": list(self.sensor_translation),
            "sensor_rpy": list(self.sensor_rpy),
            "wall_time": time.time(),
        }
        if reason is not None:
            payload["reason"] = reason
        if errors is not None:
            payload["translation_error"] = errors[0]
            payload["rotation_error"] = errors[1]
        if transform is not None:
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            payload["translation"] = [translation.x, translation.y, translation.z]
            payload["quaternion"] = [rotation.x, rotation.y, rotation.z, rotation.w]
            payload["stamp"] = transform.header.stamp.to_sec()
        if source_transform is not None:
            payload["source_stamp"] = source_transform.header.stamp.to_sec()
            source_translation = source_transform.transform.translation
            source_rotation = source_transform.transform.rotation
            payload["source_link_translation"] = [
                source_translation.x,
                source_translation.y,
                source_translation.z,
            ]
            payload["source_link_quaternion"] = [
                source_rotation.x,
                source_rotation.y,
                source_rotation.z,
                source_rotation.w,
            ]
        self.status_publisher.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo(
            "[m5_lidar_tf] %s %s -> %s (source %s)",
            state, self.parent, self.child, self.source_parent,
        )

    def _output_transform(self, translation, quaternion):
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = self.parent
        transform.child_frame_id = self.child
        transform.transform.translation.x = translation[0]
        transform.transform.translation.y = translation[1]
        transform.transform.translation.z = translation[2]
        transform.transform.rotation.x = quaternion[0]
        transform.transform.rotation.y = quaternion[1]
        transform.transform.rotation.z = quaternion[2]
        transform.transform.rotation.w = quaternion[3]
        return transform

    def _select_source(self):
        deadline = time.monotonic() + max(0.0, self.reuse_wait)
        expected_quaternion = quaternion_from_rpy(*self.rpy)
        sensor_quaternion = quaternion_from_rpy(*self.sensor_rpy)
        last_errors = None
        while not rospy.is_shutdown() and time.monotonic() <= deadline:
            if self.buffer.can_transform(
                self.source_parent, self.child, rospy.Time(0), rospy.Duration(0.0)
            ):
                existing = self.buffer.lookup_transform(
                    self.source_parent, self.child,
                    rospy.Time(0), rospy.Duration(0.0)
                )
                translation = existing.transform.translation
                rotation = existing.transform.rotation
                actual_translation = (translation.x, translation.y, translation.z)
                actual_quaternion = (rotation.x, rotation.y, rotation.z, rotation.w)
                try:
                    last_errors = extrinsic_error(
                        actual_translation,
                        actual_quaternion,
                        self.translation,
                        expected_quaternion,
                    )
                except ValueError:
                    last_errors = None
                if (
                    last_errors is not None
                    and last_errors[0] <= self.translation_tolerance
                    and last_errors[1] <= self.rotation_tolerance
                ):
                    output_translation, output_quaternion = compose_rigid_transforms(
                        actual_translation,
                        actual_quaternion,
                        self.sensor_translation,
                        sensor_quaternion,
                    )
                    output = self._output_transform(
                        output_translation, output_quaternion
                    )
                    self.static_broadcaster.sendTransform(output)
                    self._publish_status(
                        "REUSED", output, source_transform=existing,
                        errors=last_errors,
                        reason="EXISTING_EXTRINSIC_VALID_SENSOR_POSE_APPLIED",
                    )
                    return
            time.sleep(0.05)

        output_translation, output_quaternion = compose_rigid_transforms(
            self.translation,
            expected_quaternion,
            self.sensor_translation,
            sensor_quaternion,
        )
        transform = self._output_transform(output_translation, output_quaternion)
        self.static_broadcaster.sendTransform(transform)
        fallback_reason = (
            "EXISTING_EXTRINSIC_INVALID" if last_errors is not None
            else "EXISTING_EXTRINSIC_MISSING"
        )
        self._publish_status(
            "FALLBACK_PUBLISHED", transform, errors=last_errors,
            reason=fallback_reason,
        )


if __name__ == "__main__":
    rospy.init_node("m5_conditional_lidar_tf")
    ConditionalLidarTfNode()
    rospy.spin()
