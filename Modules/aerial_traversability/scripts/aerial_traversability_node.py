#!/usr/bin/env python3
"""Transform aerial PointCloud2 data into a conservative local column BEV."""

from dataclasses import replace
import json
import math
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String
import tf2_ros
from visualization_msgs.msg import Marker

from aerial_traversability.grid import (
    ColumnEvidenceGrid,
    EvidenceFrame,
    GridResult,
    GridSpec,
)
from aerial_traversability.multiview import MultiViewEvidenceLifecycle
from aerial_traversability.plane import (
    PlaneConfig,
    PointCloudWindow,
    classify_by_height,
    fit_ground_plane,
)
from aerial_traversability.validation import (
    finite_json_value,
    finite_nonzero_points,
    normalize_frame,
    rigid_transform_points,
    validate_frame,
    validate_rigid_transform,
    validate_stamp,
)


def _transform_parts(transform):
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    return (
        (translation.x, translation.y, translation.z),
        (rotation.x, rotation.y, rotation.z, rotation.w),
    )


class AerialTraversabilityNode:
    def __init__(self):
        self.world_frame = normalize_frame(rospy.get_param("~world_frame", "world"))
        self.cloud_topic = rospy.get_param("~cloud_topic", "/m5/aerial_points")
        self.expected_cloud_frame = normalize_frame(
            rospy.get_param("~expected_cloud_frame", "uav1/lidar_link")
        )
        self.task_center_topic = rospy.get_param(
            "~task_center_topic", "/m1_aerial_brick_pose/brick_pose"
        )
        self.multi_view_mode = bool(rospy.get_param("~multi_view_mode", False))
        self.viewpoint_state_topic = rospy.get_param(
            "~viewpoint_state_topic", "/m1/viewpoint_state"
        )
        self.preserve_unexpired_evidence_on_stale = bool(
            rospy.get_param("~preserve_unexpired_evidence_on_stale", False)
        )
        self.lock_task_center_after_first_evidence = bool(rospy.get_param(
            "~lock_task_center_after_first_evidence", False
        ))
        if self.preserve_unexpired_evidence_on_stale and not self.multi_view_mode:
            raise ValueError(
                "stale evidence preservation requires multi_view_mode"
            )
        if self.lock_task_center_after_first_evidence and not self.multi_view_mode:
            raise ValueError("task-center locking requires multi_view_mode")
        self.cloud_minimum_range = float(
            rospy.get_param("~cloud_minimum_range", 0.10)
        )
        self.cloud_max_age = float(rospy.get_param("~cloud_max_age", 0.50))
        self.future_tolerance = float(rospy.get_param("~future_tolerance", 0.05))
        self.tf_timeout = float(rospy.get_param("~tf_timeout", 0.15))
        self.task_center_max_age = float(
            rospy.get_param("~task_center_max_age", 2.0)
        )
        self.task_center_reset_distance = float(
            rospy.get_param("~task_center_reset_distance", 0.25)
        )
        self.crop_min_z = float(rospy.get_param("~crop_min_z", -0.30))
        self.crop_max_z = float(rospy.get_param("~crop_max_z", 2.0))
        self.ground_tolerance = float(rospy.get_param("~ground_tolerance", 0.06))
        self.min_obstacle_height = float(
            rospy.get_param("~min_obstacle_height", 0.08)
        )
        self.max_obstacle_height = float(
            rospy.get_param("~max_obstacle_height", 2.0)
        )
        self.max_map_age = float(rospy.get_param("~max_map_age", 0.45))
        self.free_semantics = rospy.get_param(
            "~free_semantics", "aerially_observed_geometric_free"
        )
        if bool(rospy.get_param("~ray_carving_enabled", False)):
            raise ValueError("M5 Step 1 forbids projected 3D free-space carving")

        self.spec = GridSpec(
            width=float(rospy.get_param("~map_width", 6.0)),
            height=float(rospy.get_param("~map_height", 6.0)),
            resolution=float(rospy.get_param("~map_resolution", 0.10)),
        )
        self.grid = ColumnEvidenceGrid(
            self.spec,
            min_ground_points=int(
                rospy.get_param("~min_ground_points_per_cell", 2)
            ),
            min_obstacle_points=int(
                rospy.get_param("~min_obstacle_points_per_cell", 2)
            ),
            window=float(rospy.get_param("~evidence_window", 0.60)),
        )
        # Multi-view occupancy evidence must persist across viewpoints, while
        # plane fitting should remain a short, current-view estimate.  Keeping
        # these windows independent prevents the RANSAC input from growing for
        # the entire mission and preserves the frozen single-view default.
        self.plane_evidence_window = float(rospy.get_param(
            "~plane_evidence_window", self.grid.window
        ))
        self.plane_window = PointCloudWindow(self.plane_evidence_window)
        self.plane_config = PlaneConfig(
            max_iterations=int(rospy.get_param("~plane_max_iterations", 100)),
            distance_threshold=float(
                rospy.get_param("~plane_distance_threshold", 0.04)
            ),
            max_tilt=float(rospy.get_param("~plane_max_tilt", math.radians(10.0))),
            expected_ground_z=float(rospy.get_param("~expected_ground_z", 0.0)),
            max_ground_height_error=float(
                rospy.get_param("~plane_max_ground_height_error", 0.20)
            ),
            min_inliers=int(rospy.get_param("~plane_min_inliers", 120)),
            min_inlier_ratio=float(
                rospy.get_param("~plane_min_inlier_ratio", 0.08)
            ),
            max_residual=float(rospy.get_param("~plane_max_residual", 0.035)),
            random_seed=int(rospy.get_param("~plane_random_seed", 17)),
        )

        self.lock = threading.RLock()
        self.multiview = MultiViewEvidenceLifecycle(self.multi_view_mode)
        self.viewpoint_state_since = 0.0
        self.task_center = None
        self.task_center_source = None
        self.task_center_generation = 0
        self.task_center_update_ignored_count = 0
        self.last_accepted_stamp = 0.0
        self.last_status = None
        self.stale_published = False

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.map_publisher = rospy.Publisher(
            "/m5/aerial_traversability", OccupancyGrid, queue_size=1
        )
        self.ground_publisher = rospy.Publisher(
            "/m5/aerial_ground_points", PointCloud2, queue_size=1
        )
        self.obstacle_publisher = rospy.Publisher(
            "/m5/aerial_obstacle_points", PointCloud2, queue_size=1
        )
        self.marker_publisher = rospy.Publisher(
            "/m5/task_region", Marker, queue_size=1
        )
        self.status_publisher = rospy.Publisher(
            "/m5/status", String, queue_size=1, latch=True
        )
        rospy.Subscriber(
            self.task_center_topic, PoseStamped, self._task_center_callback, queue_size=2
        )
        self.viewpoint_subscriber = None
        if self.multi_view_mode:
            self.viewpoint_subscriber = rospy.Subscriber(
                self.viewpoint_state_topic,
                String,
                self._viewpoint_state_callback,
                queue_size=10,
            )
        rospy.Subscriber(
            self.cloud_topic,
            PointCloud2,
            self._cloud_callback,
            queue_size=2,
            buff_size=16 * 1024 * 1024,
        )
        period = float(rospy.get_param("~stale_check_period", 0.10))
        self.timer = rospy.Timer(rospy.Duration(period), self._stale_timer)
        self._publish_status("WAITING_FOR_TASK_CENTER", "startup")

    def _viewpoint_state_callback(self, message):
        with self.lock:
            event = self.multiview.observe_state(message.data)
            self.viewpoint_state_since = rospy.Time.now().to_sec()
            if event.reset_required:
                self.grid.reset()
                self.plane_window.reset()
                self.last_accepted_stamp = 0.0
                self.stale_published = False
                self.task_center = None
                self.task_center_source = None
                self.task_center_generation += 1
                self.task_center_update_ignored_count = 0
        self._publish_status("WAITING_FOR_CLOUD", event.reason)

    def _lookup_transform(self, source_frame, stamp):
        return self.tf_buffer.lookup_transform(
            self.world_frame,
            normalize_frame(source_frame),
            stamp,
            rospy.Duration(self.tf_timeout),
        )

    def _task_center_callback(self, message):
        now = rospy.Time.now().to_sec()
        state = validate_stamp(
            now,
            message.header.stamp.to_sec(),
            self.task_center_max_age,
            self.future_tolerance,
        )
        if state != "VALID":
            self._publish_status("WAITING_FOR_TASK_CENTER", state)
            return
        frame_state = validate_frame(message.header.frame_id)
        position = message.pose.position
        source_point = np.asarray([[position.x, position.y, position.z]], dtype=np.float64)
        if frame_state != "VALID" or not np.all(np.isfinite(source_point)):
            self._publish_status("WAITING_FOR_TASK_CENTER", "INVALID_TASK_CENTER")
            return
        try:
            if normalize_frame(message.header.frame_id) == self.world_frame:
                world_point = source_point
            else:
                transform = self._lookup_transform(
                    message.header.frame_id, message.header.stamp
                )
                translation, quaternion = _transform_parts(transform)
                if validate_rigid_transform(translation, quaternion) != "VALID":
                    raise ValueError("INVALID_TASK_CENTER_TRANSFORM")
                world_point = rigid_transform_points(
                    source_point, translation, quaternion
                )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, ValueError) as error:
            self._publish_status(
                "WAITING_FOR_TASK_CENTER", "TF_MISSING:{}".format(error)
            )
            return
        with self.lock:
            had_task_center = self.task_center is not None
            # A multi-view grid is indexed around one immutable task center.
            # Once any classified frame has entered this generation, later
            # visual estimates are audit-only; even millimetre-scale drift
            # would otherwise shift the OccupancyGrid origin and invalidate
            # cell identity across viewpoints.
            if (had_task_center and
                    self.lock_task_center_after_first_evidence and
                    self.multiview.evidence_started):
                self.task_center_update_ignored_count += 1
                self._publish_status(
                    "WAITING_FOR_CLOUD",
                    "TASK_CENTER_UPDATE_IGNORED_ACTIVE_MISSION",
                )
                return
            reset = not had_task_center
            if had_task_center:
                reset = float(np.linalg.norm(
                    world_point[0, :2] - self.task_center[:2]
                )) > self.task_center_reset_distance
            self.task_center = np.array(world_point[0], copy=True)
            self.task_center_source = {
                "frame": normalize_frame(message.header.frame_id),
                "stamp": message.header.stamp.to_sec(),
                "seq": int(message.header.seq),
            }
            if reset:
                self.task_center_generation += 1
                self.grid.reset()
                self.plane_window.reset()
                self.last_accepted_stamp = 0.0
                self.stale_published = False
                if had_task_center:
                    if (not self.multi_view_mode or
                            not self.lock_task_center_after_first_evidence):
                        self.multiview.task_reset()
        self._publish_marker(message.header.stamp)
        self._publish_status("WAITING_FOR_CLOUD", "TASK_CENTER_VALID")

    @staticmethod
    def _cloud_xyz(message):
        values = list(
            point_cloud2.read_points(
                message, field_names=("x", "y", "z"), skip_nans=False
            )
        )
        return np.asarray(values, dtype=np.float64).reshape((-1, 3))

    def _cloud_callback(self, message):
        now = rospy.Time.now().to_sec()
        frame_state = validate_frame(message.header.frame_id, self.expected_cloud_frame)
        if frame_state != "VALID":
            self._publish_status("REJECTED", frame_state, message=message)
            return
        time_state = validate_stamp(
            now,
            message.header.stamp.to_sec(),
            self.cloud_max_age,
            self.future_tolerance,
        )
        if time_state != "VALID":
            self._publish_status("REJECTED", time_state, message=message)
            return
        with self.lock:
            view_allowed, view_reason = self.multiview.acceptance()
            view_generation = self.multiview.generation
            view_id = self.multiview.active_viewpoint
            viewpoint_state_since = self.viewpoint_state_since
            if not view_allowed:
                self._publish_status("REJECTED", view_reason, message=message)
                return
            if self.multi_view_mode and (
                    message.header.stamp.to_sec() + self.future_tolerance <
                    viewpoint_state_since):
                self._publish_status(
                    "REJECTED", "CLOUD_PRECEDES_VIEWPOINT_STATE", message=message
                )
                return
            if self.task_center is None:
                self._publish_status("WAITING_FOR_TASK_CENTER", "NO_TASK_CENTER")
                return
            center = np.array(self.task_center, copy=True)
            generation = self.task_center_generation
        try:
            sensor_points = finite_nonzero_points(
                self._cloud_xyz(message), self.cloud_minimum_range
            )
            transform = self._lookup_transform(
                message.header.frame_id, message.header.stamp
            )
            translation, quaternion = _transform_parts(transform)
            transform_state = validate_rigid_transform(translation, quaternion)
            if transform_state != "VALID":
                raise ValueError(transform_state)
            world_points = rigid_transform_points(
                sensor_points, translation, quaternion
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, ValueError) as error:
            self._publish_status(
                "REJECTED", "TF_MISSING:{}".format(error), message=message
            )
            return

        half_width = self.spec.width / 2.0
        half_height = self.spec.height / 2.0
        crop = (
            (world_points[:, 0] >= center[0] - half_width)
            & (world_points[:, 0] < center[0] + half_width)
            & (world_points[:, 1] >= center[1] - half_height)
            & (world_points[:, 1] < center[1] + half_height)
            & (world_points[:, 2] >= self.crop_min_z)
            & (world_points[:, 2] <= self.crop_max_z)
        )
        cropped = world_points[crop]
        with self.lock:
            if generation != self.task_center_generation:
                self._publish_status("REJECTED", "TASK_CENTER_CHANGED", message=message)
                return
            current_allowed, _current_reason = self.multiview.acceptance()
            if (not current_allowed or
                    view_generation != self.multiview.generation or
                    view_id != self.multiview.active_viewpoint):
                self._publish_status("REJECTED", "VIEWPOINT_CHANGED", message=message)
                return
            plane_points = self.plane_window.add(
                message.header.stamp.to_sec(), cropped
            )
            plane_fit_frame_count = self.plane_window.frame_count
        plane = fit_ground_plane(plane_points, center[:2], self.plane_config)
        if not plane.valid:
            self._publish_status(
                "REJECTED",
                "GROUND_PLANE_INVALID:{}".format(plane.reason),
                message=message,
                plane=plane,
                input_count=int(cropped.shape[0]),
                plane_fit_input_count=int(plane_points.shape[0]),
                plane_fit_frame_count=plane_fit_frame_count,
            )
            return
        classified = classify_by_height(
            cropped,
            plane.plane,
            self.ground_tolerance,
            self.min_obstacle_height,
            self.max_obstacle_height,
        )
        ground = cropped[classified.ground_indices]
        obstacle = cropped[classified.obstacle_indices]
        with self.lock:
            if generation != self.task_center_generation:
                self._publish_status("REJECTED", "TASK_CENTER_CHANGED", message=message)
                return
            current_allowed, _current_reason = self.multiview.acceptance()
            if (not current_allowed or
                    view_generation != self.multiview.generation or
                    view_id != self.multiview.active_viewpoint):
                self._publish_status("REJECTED", "VIEWPOINT_CHANGED", message=message)
                return
            self.grid.add(
                EvidenceFrame(
                    stamp=message.header.stamp.to_sec(),
                    ground=ground,
                    obstacle=obstacle,
                )
            )
            result = self.grid.render(now, center[:2])
            self.multiview.record_accepted_frame()
            self.last_accepted_stamp = max(
                self.last_accepted_stamp, message.header.stamp.to_sec()
            )
            self.stale_published = False
        self._publish_map(result, message.header.stamp)
        self._publish_debug_clouds(message.header.stamp, ground, obstacle)
        self._publish_marker(message.header.stamp)
        self._publish_status(
            "VALID",
            "COLUMN_EVIDENCE_UPDATED",
            message=message,
            plane=plane,
            result=result,
            input_count=int(cropped.shape[0]),
            plane_fit_input_count=int(plane_points.shape[0]),
            plane_fit_frame_count=plane_fit_frame_count,
            ground_count=int(ground.shape[0]),
            obstacle_count=int(obstacle.shape[0]),
        )

    def _publish_map(self, result: GridResult, stamp):
        message = OccupancyGrid()
        message.header.stamp = stamp
        message.header.frame_id = self.world_frame
        message.info.map_load_time = stamp
        message.info.resolution = result.resolution
        message.info.width = result.width_cells
        message.info.height = result.height_cells
        message.info.origin.position.x = result.origin_x
        message.info.origin.position.y = result.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = result.values.reshape(-1).astype(int).tolist()
        self.map_publisher.publish(message)

    def _publish_debug_clouds(self, stamp, ground, obstacle):
        header = Header(stamp=stamp, frame_id=self.world_frame)
        self.ground_publisher.publish(
            point_cloud2.create_cloud_xyz32(header, ground.astype(np.float32).tolist())
        )
        self.obstacle_publisher.publish(
            point_cloud2.create_cloud_xyz32(
                header, obstacle.astype(np.float32).tolist()
            )
        )

    def _publish_marker(self, stamp):
        with self.lock:
            if self.task_center is None:
                return
            center = np.array(self.task_center, copy=True)
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.world_frame
        marker.ns = "m5_task_region"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.04
        marker.color.r = 0.1
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.color.a = 1.0
        half_width = self.spec.width / 2.0
        half_height = self.spec.height / 2.0
        for dx, dy in (
            (-half_width, -half_height),
            (half_width, -half_height),
            (half_width, half_height),
            (-half_width, half_height),
            (-half_width, -half_height),
        ):
            marker.points.append(
                Point(x=center[0] + dx, y=center[1] + dy, z=center[2] + 0.02)
            )
        self.marker_publisher.publish(marker)

    def _unknown_only(self, now, clear_evidence=True):
        with self.lock:
            if self.task_center is None:
                return None
            center = np.array(self.task_center, copy=True)
            if clear_evidence:
                self.grid.reset()
            base = self.grid.render(now, center[:2])
        return replace(base, values=np.full_like(base.values, -1))

    def _stale_timer(self, _event):
        now = rospy.Time.now().to_sec()
        if now <= 0.0:
            return
        with self.lock:
            center_missing = self.task_center is None
            last_stamp = self.last_accepted_stamp
            already_published = self.stale_published
        if center_missing:
            self._publish_status("WAITING_FOR_TASK_CENTER", "NO_TASK_CENTER")
            return
        if last_stamp <= 0.0:
            return
        if now - last_stamp > self.max_map_age and not already_published:
            result = self._unknown_only(
                now,
                clear_evidence=(
                    not self.preserve_unexpired_evidence_on_stale
                ),
            )
            if result is not None:
                self._publish_map(result, rospy.Time.from_sec(now))
            with self.lock:
                self.stale_published = True
            self._publish_status("STALE", "MAP_EVIDENCE_EXPIRED", result=result)

    def _publish_status(
        self,
        state,
        reason,
        message=None,
        plane=None,
        result=None,
        input_count=0,
        ground_count=0,
        obstacle_count=0,
        plane_fit_input_count=0,
        plane_fit_frame_count=0,
    ):
        now = rospy.Time.now().to_sec()
        payload = {
            "state": state,
            "reason": str(reason),
            "ros_time": now,
            "wall_time": time.time(),
            "world_frame": self.world_frame,
            "cloud_topic": self.cloud_topic,
            "free_semantics": self.free_semantics,
            "ray_carving_enabled": False,
            "input_point_count": int(input_count),
            "ground_point_count": int(ground_count),
            "obstacle_point_count": int(obstacle_count),
            "plane_fit_input_count": int(plane_fit_input_count),
            "plane_fit_frame_count": int(plane_fit_frame_count),
        }
        with self.lock:
            if self.task_center is not None:
                payload["task_center"] = self.task_center.tolist()
                payload["task_center_source"] = dict(self.task_center_source)
            payload["last_accepted_stamp"] = self.last_accepted_stamp
            payload["task_center_generation"] = self.task_center_generation
            payload["task_center_update_ignored_count"] = (
                self.task_center_update_ignored_count
            )
            payload["evidence_window"] = self.grid.window
            payload["plane_evidence_window"] = self.plane_evidence_window
            payload.update(self.multiview.audit())
        if message is not None:
            payload.update(
                {
                    "source_stamp": message.header.stamp.to_sec(),
                    "source_seq": int(message.header.seq),
                    "cloud_frame": normalize_frame(message.header.frame_id),
                    "cloud_age": now - message.header.stamp.to_sec(),
                    "tf_target": self.world_frame,
                    "tf_source": normalize_frame(message.header.frame_id),
                    "tf_stamp": message.header.stamp.to_sec(),
                }
            )
        if plane is not None:
            payload.update(
                {
                    "plane_valid": bool(plane.valid),
                    "plane_reason": plane.reason,
                    "plane_inlier_count": int(plane.inlier_count),
                    "plane_inlier_ratio": float(plane.inlier_ratio),
                    "plane_residual": finite_json_value(plane.residual),
                    "plane_tilt": finite_json_value(plane.tilt),
                    "plane_center_height": finite_json_value(plane.center_height),
                }
            )
            if plane.plane is not None:
                payload["plane_normal"] = plane.plane.normal.tolist()
                payload["plane_offset"] = float(plane.plane.offset)
        if result is not None:
            free_without_ground_evidence_count = int(np.count_nonzero(
                (result.values == 0) &
                (result.ground_counts < self.grid.min_ground_points)
            ))
            occupied_override_cell_count = int(np.count_nonzero(
                (result.values == 100) &
                (result.ground_counts >= self.grid.min_ground_points)
            ))
            payload.update(
                {
                    "free_count": result.free_count,
                    "occupied_count": result.occupied_count,
                    "unknown_count": result.unknown_count,
                    "evidence_frame_count": result.frame_count,
                    "map_newest_stamp": result.newest_stamp,
                    "map_width": result.width_cells,
                    "map_height": result.height_cells,
                    "map_resolution": result.resolution,
                    "map_origin": [result.origin_x, result.origin_y],
                    "free_without_ground_evidence_count": (
                        free_without_ground_evidence_count
                    ),
                    "occupied_override_cell_count": occupied_override_cell_count,
                }
            )
        try:
            encoded = json.dumps(payload, sort_keys=True, allow_nan=False)
        except (TypeError, ValueError):
            encoded = json.dumps(
                {
                    "state": "REJECTED",
                    "reason": "NONFINITE_STATUS",
                    "ros_time": now,
                    "wall_time": time.time(),
                },
                sort_keys=True,
            )
        self.last_status = payload
        self.status_publisher.publish(String(data=encoded))


if __name__ == "__main__":
    rospy.init_node("m5_aerial_traversability")
    AerialTraversabilityNode()
    rospy.spin()
