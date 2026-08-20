#!/usr/bin/env python3
"""Archive exact-stamp Gazebo RGB/mask evidence for accepted M1 views."""

from collections import OrderedDict
import copy
import json
import pathlib
import re
import threading

import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
import numpy as np
import rospy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import tf2_ros

from system_baseline_freeze.visual_evidence import sha256_file


class FrontendVisualEvidenceNode:
    def __init__(self):
        self.output_dir = pathlib.Path(rospy.get_param("~output_dir"))
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.output_dir / "manifest.json"
        self.scenario_id = str(rospy.get_param("~scenario_id", ""))
        self.cache_size = int(rospy.get_param("~cache_size", 120))
        self.robot_frames = rospy.get_param("~robot_reference_frames", [
            "base_link", "wheel1_Link", "wheel2_Link", "wheel3_Link",
            "wheel4_Link",
            "aubo_mount_link", "aubo_i5_base_link", "shoulder_link",
            "upper_arm_link", "forearm_link", "wrist_1_link",
            "wrist_2_link", "wrist_3_link", "ee_link",
            "gripper_tcp_link",
        ])
        if not isinstance(self.robot_frames, list) or not self.robot_frames:
            raise ValueError("robot_reference_frames must be a non-empty list")
        self.robot_frames = [str(frame).lstrip("/")
                             for frame in self.robot_frames]
        # The Gazebo camera plugin retains a legacy `/uav1/camera_link`
        # Image.header.frame_id.  M1 and the actual TF tree use the optical
        # frame below, so keep the raw header for audit but never use it as a
        # TF lookup target.
        self.camera_frame = str(rospy.get_param(
            "~camera_optical_frame",
            "uav1/camera_color_optical_frame")).lstrip("/")
        self.projection_radius = int(rospy.get_param(
            "~robot_projection_radius", 12))
        if self.cache_size < 5:
            raise ValueError("cache_size must be at least 5")
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.images = OrderedDict()
        self.qualities = OrderedDict()
        self.recorded_viewpoints = set()
        self.entries = []
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        raw = message_filters.Subscriber(
            "/uav1/camera/color/image_raw", Image)
        info = message_filters.Subscriber(
            "/uav1/camera/color/camera_info", CameraInfo)
        mask = message_filters.Subscriber(
            "/m1_aerial_brick_pose/brick_mask", Image)
        debug = message_filters.Subscriber(
            "/m1_aerial_brick_pose/brick_debug_rgb", Image)
        self.sync = message_filters.TimeSynchronizer(
            [raw, info, mask, debug], queue_size=40)
        self.sync.registerCallback(self._image_cb)
        self.quality_sub = rospy.Subscriber(
            "/m1_aerial_brick_pose/quality_status", String,
            self._quality_cb, queue_size=40)

    @staticmethod
    def _stamp_ns(header):
        return int(header.stamp.secs) * 1000000000 + int(header.stamp.nsecs)

    @staticmethod
    def _safe_name(value):
        cleaned = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value)).strip("_")
        return cleaned or "unknown_view"

    def _trim(self, mapping):
        while len(mapping) > self.cache_size:
            mapping.popitem(last=False)

    def _robot_projection(self, robot_frame, raw_message, info_message, mask):
        raw_frame_id = raw_message.header.frame_id
        try:
            transform = self.tf_buffer.lookup_transform(
                self.camera_frame, robot_frame,
                raw_message.header.stamp, rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return {
                "frame": robot_frame,
                "raw_frame_id": raw_frame_id,
                "transform_frame": self.camera_frame,
                "visible": False,
                "reason": "TF_UNAVAILABLE",
            }
        point = transform.transform.translation
        if point.z <= 0.0:
            return {
                "frame": robot_frame,
                "raw_frame_id": raw_frame_id,
                "transform_frame": self.camera_frame,
                "visible": False,
                "reason": "BEHIND_CAMERA",
                "camera_xyz": [point.x, point.y, point.z],
            }
        k = info_message.K
        u = float(k[0] * point.x / point.z + k[2])
        v = float(k[4] * point.y / point.z + k[5])
        rows, columns = mask.shape[:2]
        visible = 0.0 <= u < columns and 0.0 <= v < rows
        selected_pixels = None
        if visible:
            center_u, center_v = int(round(u)), int(round(v))
            radius = self.projection_radius
            u0 = max(0, center_u - radius)
            u1 = min(columns, center_u + radius + 1)
            v0 = max(0, center_v - radius)
            v1 = min(rows, center_v + radius + 1)
            selected_pixels = int(np.count_nonzero(mask[v0:v1, u0:u1]))
        return {
            "frame": robot_frame,
            "raw_frame_id": raw_frame_id,
            "transform_frame": self.camera_frame,
            "visible": visible,
            "reason": "" if visible else "OUTSIDE_IMAGE",
            "camera_xyz": [point.x, point.y, point.z],
            "pixel": [u, v],
            "selected_mask_pixels": selected_pixels,
            "tf_stamp_ns": self._stamp_ns(raw_message.header),
        }

    def _image_cb(self, raw_message, info_message, mask_message, debug_message):
        stamp_ns = self._stamp_ns(raw_message.header)
        if (stamp_ns <= 0 or stamp_ns != self._stamp_ns(mask_message.header) or
                stamp_ns != self._stamp_ns(debug_message.header) or
                stamp_ns != self._stamp_ns(info_message.header)):
            rospy.logwarn_throttle(
                2.0, "[frontend_visual] rejected non-exact image stamps")
            return
        try:
            mask = self.bridge.imgmsg_to_cv2(
                mask_message, desired_encoding="mono8").copy()
            payload = {
                "stamp_ns": stamp_ns,
                "raw": self.bridge.imgmsg_to_cv2(
                    raw_message, desired_encoding="rgb8").copy(),
                "mask": mask,
                "debug": self.bridge.imgmsg_to_cv2(
                    debug_message, desired_encoding="rgb8").copy(),
                "robot_references": [
                    self._robot_projection(
                        frame, raw_message, info_message, mask)
                    for frame in self.robot_frames
                ],
            }
        except CvBridgeError as error:
            rospy.logwarn_throttle(2.0, "[frontend_visual] %s", error)
            return
        with self.lock:
            self.images[stamp_ns] = payload
            self.images.move_to_end(stamp_ns)
            self._trim(self.images)
            self._try_record(stamp_ns)

    def _quality_cb(self, message):
        try:
            quality = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if quality.get("state") != "VALID":
            return
        try:
            stamp_ns = (int(quality["measurement_stamp_secs"]) * 1000000000 +
                        int(quality["measurement_stamp_nsecs"]))
        except (KeyError, TypeError, ValueError):
            return
        if stamp_ns <= 0:
            return
        with self.lock:
            self.qualities[stamp_ns] = copy.deepcopy(quality)
            self.qualities.move_to_end(stamp_ns)
            self._trim(self.qualities)
            self._try_record(stamp_ns)

    @staticmethod
    def _write_png(path, image):
        if not cv2.imwrite(str(path), image):
            raise IOError("failed to write {}".format(path))

    def _try_record(self, stamp_ns):
        image = self.images.get(stamp_ns)
        quality = self.qualities.get(stamp_ns)
        if image is None or quality is None:
            return
        viewpoint = self._safe_name(quality.get("viewpoint", "unknown_view"))
        if viewpoint in self.recorded_viewpoints:
            return
        frontend = quality.get("frontend") or {}
        selected = frontend.get("selected_candidate") or {}
        candidates = frontend.get("candidates") or []
        if (frontend.get("mode") != "rgb_shape_component" or
                not isinstance(selected, dict)):
            return

        directory = self.output_dir / viewpoint
        directory.mkdir(parents=True, exist_ok=True)
        raw_bgr = cv2.cvtColor(image["raw"], cv2.COLOR_RGB2BGR)
        debug_bgr = cv2.cvtColor(image["debug"], cv2.COLOR_RGB2BGR)
        mask_bgr = cv2.cvtColor(image["mask"], cv2.COLOR_GRAY2BGR)
        composite = np.hstack((raw_bgr, mask_bgr, debug_bgr))
        cv2.putText(composite, "raw RGB", (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        width = raw_bgr.shape[1]
        cv2.putText(composite, "selected mask", (width + 12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.putText(composite, "debug RGB", (2 * width + 12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        images = {
            "raw_rgb.png": raw_bgr,
            "mask.png": image["mask"],
            "debug_rgb.png": debug_bgr,
            "composite.png": composite,
        }
        hashes = {}
        for name, value in images.items():
            path = directory / name
            self._write_png(path, value)
            hashes[name] = sha256_file(path)
        entry = {
            "scenario_id": self.scenario_id,
            "viewpoint": viewpoint,
            "measurement_stamp_ns": stamp_ns,
            "image_stamp_ns": int(image["stamp_ns"]),
            "source_seq": int(quality.get("source_seq", 0)),
            "source_image_seq": int(quality.get("source_image_seq", 0)),
            "proposal_count": int(frontend.get("proposal_count", 0)),
            "accepted_candidate_count": int(
                frontend.get("accepted_candidate_count", 0)),
            "rejected_candidate_count": sum(
                1 for item in candidates if item.get("rejection")),
            "selected_mask_pixels": int(np.count_nonzero(image["mask"])),
            "selected_candidate": copy.deepcopy(selected),
            "candidates": copy.deepcopy(candidates),
            "image_shape": [int(value) for value in image["raw"].shape],
            "robot_references": image["robot_references"],
            "files": hashes,
        }
        self.entries.append(entry)
        self.recorded_viewpoints.add(viewpoint)
        payload = {
            "schema_version": 1,
            "scenario_id": self.scenario_id,
            "entries": self.entries,
        }
        temporary = self.manifest_path.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        temporary.replace(self.manifest_path)
        rospy.loginfo(
            "[frontend_visual] captured %s stamp=%d proposals=%d rejected=%d",
            viewpoint, stamp_ns, entry["proposal_count"],
            entry["rejected_candidate_count"])


if __name__ == "__main__":
    rospy.init_node("frontend_visual_evidence")
    FrontendVisualEvidenceNode()
    rospy.spin()
