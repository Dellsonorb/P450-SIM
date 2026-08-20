#!/usr/bin/env python3
"""Associate M1 pose/quality and transform it at measurement time into odom."""

import copy
import json
import threading
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from aerial_ground_bridge.bridge_core import (
    BridgeRejected,
    DuplicateTracker,
    apply_planar_transform,
    parse_quality,
    quality_matches_pose,
    validate_planar_transform,
    validate_pose,
)


class AerialGroundBridgeNode:
    def __init__(self):
        self.trusted_source_frame = rospy.get_param("~trusted_source_frame").lstrip("/")
        self.target_frame = rospy.get_param("~target_frame").lstrip("/")
        self.calibration_id = rospy.get_param("~calibration_id")
        if not self.trusted_source_frame or not self.target_frame or not self.calibration_id:
            raise rospy.ROSInitException("frames and calibration_id must be explicit")
        self.max_pose_age = float(rospy.get_param("~max_pose_age"))
        self.future_tolerance = float(rospy.get_param("~future_tolerance"))
        self.pairing_window = float(rospy.get_param("~pairing_window"))
        self.cache_timeout = float(rospy.get_param("~cache_timeout"))
        self.tf_timeout = float(rospy.get_param("~tf_timeout"))
        self.planar_tolerance = float(rospy.get_param("~planar_tolerance"))
        self.position_tolerance = float(rospy.get_param("~quality_position_tolerance"))
        self.yaw_tolerance = float(rospy.get_param("~quality_yaw_tolerance"))

        self.lock = threading.RLock()
        self.pose_cache = {}
        self.quality_cache = {}
        self.duplicates = DuplicateTracker()
        self.audit_viewpoint_state = "UNSEEN"
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.pose_pub = rospy.Publisher(
            "/ground_pick/known_brick_pose", PoseStamped,
            queue_size=1, latch=False,
        )
        self.quality_pub = rospy.Publisher(
            "/ground_pick/aerial_perception_quality", String,
            queue_size=10, latch=False,
        )
        self.status_pub = rospy.Publisher(
            "/ground_pick/aerial_bridge/status", String,
            queue_size=10, latch=True,
        )
        rospy.Subscriber(
            "/m1_aerial_brick_pose/brick_pose", PoseStamped,
            self._pose_cb, queue_size=10,
        )
        rospy.Subscriber(
            "/m1_aerial_brick_pose/quality_status", String,
            self._quality_cb, queue_size=10,
        )
        rospy.Subscriber(
            "/m1/viewpoint_state", String,
            self._viewpoint_state_cb, queue_size=10,
        )
        self.expiry_timer = rospy.Timer(
            rospy.Duration(min(0.1, self.cache_timeout / 2.0)),
            self._expiry_cb,
        )
        self._publish_status("WAITING", reason="AWAITING_MATCHED_MEASUREMENT")

    def _viewpoint_state_cb(self, message):
        with self.lock:
            self.audit_viewpoint_state = message.data

    @staticmethod
    def _ros_time_fields(stamp):
        return int(stamp.secs), int(stamp.nsecs)

    def _status_payload(self, state, reason, key=None, source_frame=None, **details):
        ros_now = rospy.Time.now()
        payload = {
            "state": state,
            "reason": reason,
            "source_frame": source_frame or self.trusted_source_frame,
            "target_frame": self.target_frame,
            "calibration_id": self.calibration_id,
            "audit_viewpoint_state": self.audit_viewpoint_state,
            "status_ros_time": ros_now.to_sec(),
            "status_wall_time": time.time(),
        }
        if key is not None:
            payload.update({
                "measurement_stamp_secs": key.secs,
                "measurement_stamp_nsecs": key.nsecs,
                "source_seq": key.seq,
            })
        payload.update(details)
        return payload

    def _publish_status(self, state, reason, key=None, source_frame=None, **details):
        payload = self._status_payload(state, reason, key, source_frame, **details)
        self.status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _reject(self, error, key=None, source_frame=None):
        reason = error.reason if isinstance(error, BridgeRejected) else str(error)
        detail = error.detail if isinstance(error, BridgeRejected) else str(error)
        self._publish_status("REJECTED", reason, key, source_frame, detail=detail)

    def _validate_pose_message(self, pose_message, now):
        position = pose_message.pose.position
        orientation = pose_message.pose.orientation
        return validate_pose(
            frame_id=pose_message.header.frame_id,
            secs=int(pose_message.header.stamp.secs),
            nsecs=int(pose_message.header.stamp.nsecs),
            seq=int(pose_message.header.seq),
            position=(position.x, position.y, position.z),
            quaternion=(orientation.x, orientation.y, orientation.z, orientation.w),
            now_secs=int(now.secs),
            now_nsecs=int(now.nsecs),
            trusted_frame=self.trusted_source_frame,
            max_pose_age=self.max_pose_age,
            future_tolerance=self.future_tolerance,
            planar_tolerance=self.planar_tolerance,
        )

    def _pose_cb(self, pose_message):
        now = rospy.Time.now()
        with self.lock:
            try:
                validated = self._validate_pose_message(pose_message, now)
                self.duplicates.ensure_new(validated.key)
                self.pose_cache[validated.key] = (
                    copy.deepcopy(pose_message), validated, now
                )
                self._try_pair(validated.key, now)
            except BridgeRejected as error:
                key = getattr(locals().get("validated"), "key", None)
                self._reject(error, key, pose_message.header.frame_id)

    def _quality_cb(self, quality_message):
        now = rospy.Time.now()
        self.quality_pub.publish(quality_message)
        with self.lock:
            try:
                quality = parse_quality(quality_message.data)
                self.duplicates.ensure_new(quality.key)
                self.quality_cache[quality.key] = (quality, quality_message.data, now)
                self._try_pair(quality.key, now)
            except BridgeRejected as error:
                key = getattr(locals().get("quality"), "key", None)
                self._reject(error, key)

    def _try_pair(self, key, now):
        if key not in self.pose_cache or key not in self.quality_cache:
            return
        pose_message, validated, pose_received = self.pose_cache[key]
        quality, raw_quality, quality_received = self.quality_cache[key]
        del raw_quality
        self.pose_cache.pop(key, None)
        self.quality_cache.pop(key, None)
        if abs((pose_received - quality_received).to_sec()) > self.pairing_window:
            raise BridgeRejected("PAIRING_WINDOW")
        validated = self._validate_pose_message(pose_message, now)
        self.duplicates.ensure_new(key)
        quality_matches_pose(
            quality, validated, self.position_tolerance, self.yaw_tolerance
        )
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                validated.frame_id,
                pose_message.header.stamp,
                rospy.Duration(self.tf_timeout),
            )
        except tf2_ros.TransformException as error:
            raise BridgeRejected("TF_MISSING", str(error))
        translation_message = transform.transform.translation
        rotation_message = transform.transform.rotation
        translation = (
            translation_message.x, translation_message.y, translation_message.z,
        )
        transform_yaw = validate_planar_transform(
            translation,
            (rotation_message.x, rotation_message.y,
             rotation_message.z, rotation_message.w),
            self.planar_tolerance,
        )
        output = apply_planar_transform(
            validated, translation, transform_yaw, self.target_frame
        )
        message = PoseStamped()
        message.header.seq = output.key.seq
        message.header.stamp = pose_message.header.stamp
        message.header.frame_id = output.frame_id
        message.pose.position.x, message.pose.position.y, message.pose.position.z = output.position
        orientation = message.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = output.quaternion
        self.pose_pub.publish(message)
        output_seq = int(message.header.seq)
        self.duplicates.mark_published(key)
        self._publish_status(
            "PUBLISHED", "VALID", key, pose_message.header.frame_id,
            quality_viewpoint=quality.viewpoint,
            x=output.position[0], y=output.position[1], z=output.position[2],
            yaw=output.yaw,
            output_seq=output_seq,
            publication_wall_time=time.time(),
        )

    def _expiry_cb(self, _event):
        now = rospy.Time.now()
        with self.lock:
            for cache in (self.pose_cache, self.quality_cache):
                expired = [
                    key for key, item in cache.items()
                    if (now - item[-1]).to_sec() > self.cache_timeout
                ]
                for key in expired:
                    cache.pop(key, None)
                    self._publish_status("REJECTED", "UNPAIRED_TIMEOUT", key)


if __name__ == "__main__":
    rospy.init_node("aerial_ground_bridge")
    AerialGroundBridgeNode()
    rospy.spin()
