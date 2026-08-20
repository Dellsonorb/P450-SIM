#!/usr/bin/env python3
"""Task-aware, wire-compatible replacement for the pose-only approach node."""

import copy
from dataclasses import asdict, replace
import json
import math
import queue
import threading
import time

import actionlib
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from aerial_ground_bridge.bridge_core import BridgeRejected, parse_quality
from bunker_navigation.approach_pose import (
    candidate_bearing_is_supported,
    candidate_is_clear,
    costmap_is_ready,
    path_sweep_avoids_target,
)
from bunker_navigation.costmap_sweep import CostmapGrid, pad_footprint
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan, GetPlanRequest
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from task_aware_approach.feasibility import (
    CandidateEvidence,
    InvalidEvidence,
    ScoringWeights,
    interpolate_plan_path,
    manipulation_metrics,
    observability_metrics,
    select_candidate,
    validate_costmap_metadata,
    validate_optional_path_frame,
    validate_plan_geometry,
    validate_planar_quaternion,
    validate_planar_transform,
    validate_snapshot_time,
)
from task_aware_approach.aerial_evidence import (
    AerialEvidenceEvaluator,
    AerialGridMessage,
    AerialSnapshotError,
    ExactAerialPairCache,
    PlanarTransform,
    validate_snapshot,
)
from task_aware_approach.model import (
    MeasurementKey,
    generate_candidates,
    normalize_angle,
)


def _finite(value, name):
    converted = float(value)
    if not math.isfinite(converted):
        raise ValueError("{} must be finite".format(name))
    return converted


def _key_document(key):
    return {
        "measurement_stamp_secs": key.secs,
        "measurement_stamp_nsecs": key.nsecs,
        "source_seq": key.seq,
    }


class TaskAwareApproachNode:
    def __init__(self):
        self.input_topic = rospy.get_param(
            "~input_topic", "/m4/keyed_approach_known_brick_pose")
        self.quality_topic = rospy.get_param(
            "~quality_topic", "/ground_pick/aerial_perception_quality")
        self.output_topic = rospy.get_param(
            "~output_topic", "/bunker/approach_pose")
        self.status_topic = rospy.get_param(
            "~status_topic", "/bunker/approach_status")
        self.feasibility_topic = rospy.get_param(
            "~feasibility_topic", "/m4/task_feasibility")
        self.marker_topic = rospy.get_param(
            "~marker_topic", "/m4/candidate_markers")
        self.target_frame = rospy.get_param("~target_frame", "odom").lstrip("/")
        self.robot_frame = rospy.get_param("~robot_frame", "base_link").lstrip("/")
        self.costmap_topic = rospy.get_param(
            "~costmap_topic", "/move_base/global_costmap/costmap")
        self.make_plan_service = rospy.get_param(
            "~make_plan_service", "/move_base/make_plan")
        self.move_base_action = rospy.get_param("~move_base_action", "/move_base")
        self.decision_mode = rospy.get_param(
            "~decision_mode", "m4_task_aware")
        self.m5_task_aware = self.decision_mode == "m5_task_aware"
        self.aerial_map_topic = rospy.get_param(
            "~aerial_map_topic", "/m5/aerial_traversability")
        self.aerial_status_topic = rospy.get_param(
            "~aerial_status_topic", "/m5/status")
        self.aerial_frame = rospy.get_param(
            "~aerial_frame", "world").lstrip("/")
        self.aerial_map_max_age = float(rospy.get_param(
            "~aerial_map_max_age", 0.50))
        self.aerial_pair_timeout = float(rospy.get_param(
            "~aerial_pair_timeout", 5.0))
        self.aerial_cache_capacity = int(rospy.get_param(
            "~aerial_cache_capacity", 64))
        self.aerial_task_center_tolerance = float(rospy.get_param(
            "~aerial_task_center_tolerance", 0.25))
        self.aerial_map_center_tolerance = float(rospy.get_param(
            "~aerial_map_center_tolerance", 1e-6))
        self.aerial_origin_planarity_tolerance = float(rospy.get_param(
            "~aerial_origin_planarity_tolerance", 1e-6))
        self.aerial_evaluator = AerialEvidenceEvaluator(
            free_reward=float(rospy.get_param("~aerial_free_reward", 0.05)),
            unknown_penalty=float(rospy.get_param(
                "~aerial_unknown_penalty", 0.10)),
        )

        self.radial_count = int(rospy.get_param("~radial_count", 8))
        self.work_distance = float(rospy.get_param("~work_distance", 0.67))
        self.arm_offset = tuple(rospy.get_param("~arm_offset", [0.15, 0.0]))
        self.manipulation_reach = tuple(rospy.get_param(
            "~manipulation_reach", [0.64, 0.88]))
        self.manipulation_lateral_limit = float(rospy.get_param(
            "~manipulation_lateral_limit", 0.12))
        self.refine_forward_bounds = tuple(rospy.get_param(
            "~refine_forward_bounds", [0.75, 0.86]))
        self.refine_lateral_limit = float(rospy.get_param(
            "~refine_lateral_limit", 0.09))
        self.uncertainty_floor = float(rospy.get_param(
            "~position_uncertainty_floor", 0.005))
        self.max_position_spread = float(rospy.get_param(
            "~max_position_spread", 0.10))
        self.max_yaw_spread = float(rospy.get_param("~max_yaw_spread", 0.20))

        weights = rospy.get_param("~score_weights", {
            "path": 0.45, "initial_turn": 0.15,
            "manipulation": 0.25, "observability": 0.15,
        })
        self.weights = ScoringWeights(
            float(weights["path"]), float(weights["initial_turn"]),
            float(weights["manipulation"]),
            float(weights["observability"]),
        )
        self.path_length_scale = float(rospy.get_param(
            "~path_length_scale", 5.0))
        footprint = rospy.get_param(
            "~footprint", [[-0.50, -0.37], [-0.50, 0.37],
                           [0.50, 0.37], [0.50, -0.37]])
        self.robot_body_footprint = tuple(
            (float(point[0]), float(point[1])) for point in footprint)
        self.footprint = pad_footprint(
            self.robot_body_footprint,
            float(rospy.get_param("~footprint_padding", 0.02)),
        )
        self.brick_length = float(rospy.get_param("~brick_length", 0.240))
        self.brick_width = float(rospy.get_param("~brick_width", 0.115))
        self.target_safety_padding = float(rospy.get_param(
            "~target_safety_padding", 0.03))
        self.target_sweep_linear_step = float(rospy.get_param(
            "~target_sweep_linear_step", 0.025))
        self.target_sweep_angular_step = float(rospy.get_param(
            "~target_sweep_angular_step", 0.025))
        self.lethal_cost_threshold = int(rospy.get_param(
            "~lethal_cost_threshold", 100))
        self.costmap_max_age = float(rospy.get_param("~costmap_max_age", 1.0))
        self.costmap_settle_duration = float(rospy.get_param(
            "~costmap_settle_duration", 0.8))
        self.input_wait_timeout = float(rospy.get_param(
            "~input_wait_timeout", 10.0))
        self.quality_cache_timeout = float(rospy.get_param(
            "~quality_cache_timeout", 180.0))
        self.official_pair_timeout = float(rospy.get_param(
            "~official_pair_timeout", 5.0))
        self.max_pose_age = float(rospy.get_param("~max_pose_age", 60.0))
        self.future_tolerance = float(rospy.get_param(
            "~future_tolerance", 0.05))
        self.tf_timeout = float(rospy.get_param("~tf_timeout", 2.0))
        self.transform_max_age = float(rospy.get_param(
            "~transform_max_age", 0.5))
        self.plan_call_timeout = float(rospy.get_param(
            "~plan_call_timeout", 3.0))
        self.plan_tolerance = float(rospy.get_param("~plan_tolerance", 0.05))
        self.plan_start_position_tolerance = float(rospy.get_param(
            "~plan_start_position_tolerance", 0.15))
        self.plan_endpoint_position_tolerance = float(rospy.get_param(
            "~plan_endpoint_position_tolerance", 0.15))
        self.plan_endpoint_yaw_tolerance = float(rospy.get_param(
            "~plan_endpoint_yaw_tolerance", 0.35))
        self.planarity_tolerance = float(rospy.get_param(
            "~planarity_tolerance", 0.05))
        self.direct_drive_bearing_limit = math.radians(float(rospy.get_param(
            "~direct_drive_bearing_limit_deg", 30.0)))
        self.heading_gate_entry_bearing = math.radians(float(rospy.get_param(
            "~heading_gate_entry_bearing_deg", 100.0)))
        self.navigation_timeout = float(rospy.get_param(
            "~navigation_timeout", 90.0))
        self._validate_parameters()

        self.lock = threading.RLock()
        self.pose_cache = {}
        self.quality_cache = {}
        self.processed = set()
        self.active = False
        self.input_closed = False
        self.selected_source_key = None
        self.costmap = None
        self.costmap_received_at = None
        self.costmap_stamp = None
        self.active_goal = False
        self.aerial_pairs = ExactAerialPairCache(self.aerial_cache_capacity)
        self.aerial_last_error = None

        self.listener = tf.TransformListener()
        self.move_base = actionlib.SimpleActionClient(self.move_base_action,
                                                       MoveBaseAction)
        self.make_plan = rospy.ServiceProxy(self.make_plan_service, GetPlan)
        self.output = rospy.Publisher(
            self.output_topic, PoseStamped, queue_size=1, latch=True)
        self.status = rospy.Publisher(
            self.status_topic, String, queue_size=20, latch=True)
        self.feasibility = rospy.Publisher(
            self.feasibility_topic, String, queue_size=20, latch=True)
        self.markers = rospy.Publisher(
            self.marker_topic, MarkerArray, queue_size=1, latch=True)
        rospy.Subscriber(
            self.costmap_topic, OccupancyGrid, self._costmap_cb, queue_size=1)
        rospy.Subscriber(
            self.input_topic, PoseStamped, self._pose_cb, queue_size=10)
        rospy.Subscriber(
            self.quality_topic, String, self._quality_cb, queue_size=10)
        self.aerial_map_subscriber = None
        self.aerial_status_subscriber = None
        if self.m5_task_aware:
            self.aerial_map_subscriber = rospy.Subscriber(
                self.aerial_map_topic, OccupancyGrid,
                self._aerial_map_cb, queue_size=4)
            self.aerial_status_subscriber = rospy.Subscriber(
                self.aerial_status_topic, String,
                self._aerial_status_cb, queue_size=20)
        self.expiry_timer = rospy.Timer(rospy.Duration(0.5), self._expiry_cb)
        rospy.on_shutdown(self._shutdown)
        self._publish_status("READY", "AWAITING_MATCHED_POSE_QUALITY")

    def _validate_parameters(self):
        positive = (
            self.work_distance, self.manipulation_lateral_limit,
            self.refine_lateral_limit, self.path_length_scale,
            self.input_wait_timeout, self.quality_cache_timeout,
            self.official_pair_timeout, self.max_pose_age, self.tf_timeout,
            self.transform_max_age, self.plan_call_timeout,
            self.plan_tolerance,
            self.plan_start_position_tolerance,
            self.plan_endpoint_position_tolerance,
            self.plan_endpoint_yaw_tolerance, self.navigation_timeout,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise rospy.ROSInitException("M4 positive parameters are invalid")
        if len(self.arm_offset) != 2 or len(self.manipulation_reach) != 2 or \
                len(self.refine_forward_bounds) != 2:
            raise rospy.ROSInitException("M4 envelope dimensions are invalid")
        if self.max_position_spread <= 0.0 or self.max_yaw_spread <= 0.0:
            raise rospy.ROSInitException("M4 quality limits are invalid")
        if not math.isfinite(self.future_tolerance) or self.future_tolerance < 0.0:
            raise rospy.ROSInitException("M4 future tolerance is invalid")
        if self.plan_endpoint_position_tolerance > self.plan_tolerance:
            raise rospy.ROSInitException(
                "M4 endpoint tolerance exceeds make_plan tolerance")
        if self.decision_mode not in ("m4_task_aware", "m5_task_aware"):
            raise rospy.ROSInitException("unsupported task-aware decision mode")
        aerial_positive = (
            self.aerial_map_max_age, self.aerial_pair_timeout,
            self.aerial_task_center_tolerance,
        )
        if any(not math.isfinite(value) or value <= 0.0
               for value in aerial_positive):
            raise rospy.ROSInitException("M5 aerial parameters are invalid")
        if (self.aerial_cache_capacity <= 0 or
                not math.isfinite(self.aerial_map_center_tolerance) or
                self.aerial_map_center_tolerance < 0.0 or
                not math.isfinite(self.aerial_origin_planarity_tolerance) or
                self.aerial_origin_planarity_tolerance < 0.0 or
                not self.aerial_frame):
            raise rospy.ROSInitException("M5 aerial metadata policy is invalid")

    @staticmethod
    def _message_key(message):
        return MeasurementKey(
            int(message.header.stamp.secs), int(message.header.stamp.nsecs),
            int(message.header.seq))

    def _pose_values(self, message):
        if message.header.frame_id.lstrip("/") != self.target_frame:
            raise ValueError("UNTRUSTED_FRAME")
        key = self._message_key(message)
        if key.secs == 0 and key.nsecs == 0:
            raise ValueError("ZERO_STAMP")
        now = rospy.Time.now()
        age = now.to_sec() - message.header.stamp.to_sec()
        if age > self.max_pose_age:
            raise ValueError("STALE")
        if age < -self.future_tolerance:
            raise ValueError("FUTURE_STAMP")
        position = message.pose.position
        values = tuple(_finite(value, "brick position") for value in (
            position.x, position.y, position.z))
        orientation = message.pose.orientation
        quaternion = tuple(_finite(value, "brick quaternion") for value in (
            orientation.x, orientation.y, orientation.z, orientation.w))
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm <= 1e-9:
            raise ValueError("INVALID_QUATERNION")
        quaternion = tuple(value / norm for value in quaternion)
        roll, pitch, yaw = tf.transformations.euler_from_quaternion(quaternion)
        if (abs(roll) > self.planarity_tolerance or
                abs(pitch) > self.planarity_tolerance):
            raise ValueError("NON_PLANAR_POSE")
        return key, (values[0], values[1], normalize_angle(yaw)), values[2]

    def _quality_values(self, message):
        quality = parse_quality(message.data)
        key = MeasurementKey(
            quality.key.secs, quality.key.nsecs, quality.key.seq)
        payload = quality.payload
        position_spread = _finite(payload["position_spread"], "position_spread")
        yaw_spread = _finite(payload["yaw_spread"], "yaw_spread")
        if position_spread < 0.0 or position_spread > self.max_position_spread:
            raise ValueError("POSITION_SPREAD")
        if yaw_spread < 0.0 or yaw_spread > self.max_yaw_spread:
            raise ValueError("YAW_SPREAD")
        return key, {
            "viewpoint": quality.viewpoint,
            "position_spread": position_spread,
            "yaw_spread": yaw_spread,
            "raw": copy.deepcopy(payload),
        }

    def _publish_json(self, publisher, payload):
        publisher.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _publish_status(self, state, reason="", key=None, **details):
        payload = {
            "state": state,
            "reason": reason,
            "status_ros_time": rospy.Time.now().to_sec(),
            "status_wall_time": time.time(),
        }
        if key is not None:
            payload.update(_key_document(key))
        payload.update(details)
        self._publish_json(self.status, payload)
        rospy.loginfo("[M4_APPROACH] %s", json.dumps(payload, sort_keys=True))

    def _publish_input_diagnostic(self, reason, key=None,
                                  state="INPUT_IGNORED", **details):
        payload = {
            "state": state,
            "reason": reason,
            "status_ros_time": rospy.Time.now().to_sec(),
            "status_wall_time": time.time(),
        }
        if key is not None:
            payload.update(_key_document(key))
        payload.update(details)
        self._publish_json(self.feasibility, payload)
        rospy.loginfo("[M4_INPUT] %s", json.dumps(payload, sort_keys=True))

    def _costmap_cb(self, message):
        now = rospy.Time.now()
        orientation = message.info.origin.orientation
        try:
            validate_costmap_metadata(
                message.header.frame_id, self.target_frame,
                message.header.stamp.to_sec(), now.to_sec(),
                message.info.origin.position.z,
                (orientation.x, orientation.y, orientation.z, orientation.w),
                self.costmap_max_age, self.future_tolerance,
                self.planarity_tolerance)
            grid = CostmapGrid(
                message.info.width, message.info.height,
                message.info.resolution,
                message.info.origin.position.x,
                message.info.origin.position.y, message.data)
        except (InvalidEvidence, TypeError, ValueError) as error:
            with self.lock:
                self.costmap = None
                self.costmap_received_at = None
                self.costmap_stamp = None
            rospy.logwarn_throttle(
                2.0, "[M4_APPROACH] rejected costmap: %s", error)
            return
        with self.lock:
            self.costmap = grid
            self.costmap_received_at = now
            self.costmap_stamp = copy.deepcopy(message.header.stamp)

    def _aerial_map_cb(self, message):
        """Cache immutable map fields by their original cloud stamp."""
        received_ns = rospy.Time.now().to_nsec()
        orientation = message.info.origin.orientation
        try:
            stamp_ns = message.header.stamp.to_nsec()
            copied = AerialGridMessage(
                stamp_ns=stamp_ns,
                frame_id=message.header.frame_id,
                width=message.info.width,
                height=message.info.height,
                resolution=message.info.resolution,
                origin_x=message.info.origin.position.x,
                origin_y=message.info.origin.position.y,
                origin_z=message.info.origin.position.z,
                origin_quaternion=(
                    orientation.x, orientation.y,
                    orientation.z, orientation.w),
                data=tuple(message.data),
            )
            if stamp_ns <= 0:
                raise ValueError("zero map stamp")
            with self.lock:
                self.aerial_pairs.put_map(stamp_ns, copied, received_ns)
        except (TypeError, ValueError) as error:
            with self.lock:
                self.aerial_last_error = (
                    "AERIAL_MAP_INVALID", str(error), received_ns)
            rospy.logwarn_throttle(
                2.0, "[M5_EVIDENCE] rejected map envelope: %s", error)

    def _aerial_status_cb(self, message):
        """Cache only a status carrying an auditable original source stamp."""
        received_ns = rospy.Time.now().to_nsec()
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError("status payload is not an object")
            source_stamp = _finite(payload["source_stamp"], "source_stamp")
            stamp_ns = int(round(payload["source_stamp"] * 1000000000))
            if source_stamp <= 0.0 or stamp_ns <= 0:
                raise ValueError("source_stamp is not positive")
            with self.lock:
                self.aerial_pairs.put_status(
                    stamp_ns, copy.deepcopy(payload), received_ns)
                self.aerial_last_error = None
        except (KeyError, TypeError, ValueError) as error:
            with self.lock:
                self.aerial_last_error = (
                    "AERIAL_STATUS_INVALID", str(error), received_ns)
            rospy.logwarn_throttle(
                2.0, "[M5_EVIDENCE] rejected status envelope: %s", error)

    def _exact_aerial_transform(self, source_frame, stamp):
        """Return planar ``aerial_frame <- source_frame`` at exact stamp."""
        try:
            self.listener.waitForTransform(
                self.aerial_frame, source_frame, stamp,
                rospy.Duration(self.tf_timeout))
            translation, quaternion = self.listener.lookupTransform(
                self.aerial_frame, source_frame, stamp)
            values = tuple(_finite(value, "aerial transform translation")
                           for value in translation)
            if abs(values[2]) > self.planarity_tolerance:
                raise AerialSnapshotError(
                    "AERIAL_TF_INVALID", "non-planar translation")
            yaw = validate_planar_quaternion(
                quaternion, self.planarity_tolerance, "aerial transform")
            return PlanarTransform(values[0], values[1], yaw)
        except AerialSnapshotError:
            raise
        except (InvalidEvidence, tf.Exception, TypeError, ValueError) as error:
            raise AerialSnapshotError("AERIAL_TF_MISSING", str(error))

    def _brick_task_center_at_measurement(self, message):
        """Transform the Brick at the original coarse measurement stamp."""
        if message.header.stamp.to_nsec() <= 0:
            raise AerialSnapshotError("AERIAL_TF_MISSING", "zero Brick stamp")
        transform = self._exact_aerial_transform(
            message.header.frame_id.lstrip("/"), message.header.stamp)
        x = _finite(message.pose.position.x, "Brick x")
        y = _finite(message.pose.position.y, "Brick y")
        cosine = math.cos(transform.yaw)
        sine = math.sin(transform.yaw)
        return (
            transform.x + cosine * x - sine * y,
            transform.y + sine * x + cosine * y,
        )

    def _fresh_aerial_snapshot(self, expected_task_center):
        with self.lock:
            pair = self.aerial_pairs.newest_pair()
            map_count = self.aerial_pairs.map_count
            status_count = self.aerial_pairs.status_count
            last_error = self.aerial_last_error
        if pair is None:
            if map_count and status_count:
                raise AerialSnapshotError("AERIAL_PAIR_KEY_MISMATCH")
            if last_error is not None:
                raise AerialSnapshotError(last_error[0], last_error[1])
            raise AerialSnapshotError("AERIAL_MAP_MISSING")
        _key, grid, map_received_ns, payload, status_received_ns = pair
        return validate_snapshot(
            grid, payload,
            now_ns=rospy.Time.now().to_nsec(),
            map_received_ns=map_received_ns,
            status_received_ns=status_received_ns,
            expected_frame=self.aerial_frame,
            max_age_ns=int(round(self.aerial_map_max_age * 1000000000)),
            future_tolerance_ns=int(round(
                self.future_tolerance * 1000000000)),
            expected_task_center_xy=expected_task_center,
            task_center_tolerance=self.aerial_task_center_tolerance,
            map_center_tolerance=self.aerial_map_center_tolerance,
            planarity_tolerance=self.aerial_origin_planarity_tolerance,
        )

    def _wait_aerial_snapshot(self, expected_task_center):
        deadline = time.monotonic() + self.aerial_pair_timeout
        last_error = AerialSnapshotError("AERIAL_MAP_MISSING")
        retryable = {
            "AERIAL_MAP_MISSING", "AERIAL_PAIR_KEY_MISMATCH",
            "AERIAL_MAP_STALE", "AERIAL_STATUS_INVALID",
        }
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                return self._fresh_aerial_snapshot(expected_task_center)
            except AerialSnapshotError as error:
                last_error = error
                if error.reason not in retryable:
                    raise
            rospy.rostime.wallsleep(0.02)
        raise last_error

    def _aerial_plan_transform(self, snapshot):
        stamp = rospy.Time(
            secs=snapshot.stamp_ns // 1000000000,
            nsecs=snapshot.stamp_ns % 1000000000)
        return self._exact_aerial_transform(self.target_frame, stamp)

    def _evaluate_aerial_path(self, path, brick_pose, expected_task_center,
                              wait_for_pair=False):
        snapshot = (self._wait_aerial_snapshot(expected_task_center)
                    if wait_for_pair else
                    self._fresh_aerial_snapshot(expected_task_center))
        transform = self._aerial_plan_transform(snapshot)
        return self.aerial_evaluator.evaluate(
            snapshot=snapshot,
            path=path,
            padded_footprint=self.footprint,
            planar_transform=transform,
            linear_step=self.target_sweep_linear_step,
            angular_step=self.target_sweep_angular_step,
            task_center_error=snapshot.task_center_error,
            transform_stamp_ns=snapshot.stamp_ns,
            target_pose=brick_pose,
            target_size=(self.brick_length, self.brick_width),
            self_footprint=self.robot_body_footprint,
        )

    def _pose_cb(self, message):
        received_ros = rospy.Time.now()
        received_wall = time.monotonic()
        try:
            key, brick_pose, brick_z = self._pose_values(message)
        except (ValueError, TypeError) as error:
            self._publish_status("REJECTED", str(error))
            return
        with self.lock:
            if key in self.processed:
                self._publish_input_diagnostic(
                    "SOURCE_KEY", key, state="DUPLICATE_IGNORED")
                return
            if self.input_closed:
                self.processed.add(key)
                self._publish_input_diagnostic("INPUT_CLOSED", key)
                return
            self.pose_cache[key] = (
                copy.deepcopy(message), brick_pose, brick_z,
                received_ros, received_wall)
            self._try_pair_locked(key)

    def _quality_cb(self, message):
        received_wall = time.monotonic()
        try:
            key, quality = self._quality_values(message)
        except (BridgeRejected, KeyError, TypeError, ValueError) as error:
            reason = error.reason if isinstance(error, BridgeRejected) else str(error)
            self._publish_input_diagnostic("INVALID_QUALITY", detail=reason)
            return
        with self.lock:
            if key in self.processed:
                self._publish_input_diagnostic(
                    "QUALITY_KEY", key, state="DUPLICATE_IGNORED")
                return
            if self.input_closed:
                self.processed.add(key)
                self._publish_input_diagnostic("INPUT_CLOSED", key)
                return
            self.quality_cache[key] = (quality, received_wall)
            self._try_pair_locked(key)

    def _try_pair_locked(self, key):
        if key not in self.pose_cache or key not in self.quality_cache:
            return
        if self.active:
            self.processed.add(key)
            self.pose_cache.pop(key, None)
            self.quality_cache.pop(key, None)
            self._publish_status("REJECTED", "BUSY", key)
            return
        pose_item = self.pose_cache.pop(key)
        quality_item = self.quality_cache.pop(key)
        discarded = (set(self.pose_cache) | set(self.quality_cache)) - {key}
        self.processed.update(discarded)
        self.pose_cache.clear()
        self.quality_cache.clear()
        self.processed.add(key)
        self.selected_source_key = key
        self.input_closed = True
        self.active = True
        if discarded:
            self._publish_input_diagnostic(
                "NON_SELECTED_KEYS_CLEARED", key,
                discarded_count=len(discarded))
        worker = threading.Thread(
            target=self._process, args=(key, pose_item, quality_item[0]))
        worker.daemon = True
        worker.start()

    def _expiry_cb(self, _event):
        now = time.monotonic()
        expired_official = []
        expired_quality = []
        with self.lock:
            keys = set(self.pose_cache) | set(self.quality_cache)
            for key in keys:
                pose_item = self.pose_cache.get(key)
                quality_item = self.quality_cache.get(key)
                if (pose_item is not None and
                        now - pose_item[4] > self.official_pair_timeout):
                    self.pose_cache.pop(key, None)
                    self.quality_cache.pop(key, None)
                    self.processed.add(key)
                    expired_official.append(key)
                elif (pose_item is None and quality_item is not None and
                      now - quality_item[1] > self.quality_cache_timeout):
                    self.quality_cache.pop(key, None)
                    self.processed.add(key)
                    expired_quality.append(key)
        for key in expired_official:
            self._publish_status("REJECTED", "POSE_QUALITY_PAIR_TIMEOUT", key)
        for key in expired_quality:
            self._publish_input_diagnostic("UNMATCHED_QUALITY_EXPIRED", key)

    def _wait_ready(self, input_received_at):
        wall_deadline = time.monotonic() + self.input_wait_timeout
        while not rospy.is_shutdown() and time.monotonic() < wall_deadline:
            with self.lock:
                now = rospy.Time.now()
                ready = self.costmap is not None and costmap_is_ready(
                    self.costmap_received_at.to_sec()
                    if self.costmap_received_at is not None else None,
                    now.to_sec(), input_received_at.to_sec(),
                    self.costmap_max_age, self.costmap_settle_duration,
                )
            if ready and self.move_base.wait_for_server(rospy.Duration(0.1)):
                try:
                    rospy.wait_for_service(self.make_plan_service, timeout=0.1)
                    return True
                except rospy.ROSException:
                    pass
            rospy.rostime.wallsleep(0.05)
        return False

    def _robot_pose(self):
        self.listener.waitForTransform(
            self.target_frame, self.robot_frame, rospy.Time(0),
            rospy.Duration(self.tf_timeout))
        planning_stamp = self.listener.getLatestCommonTime(
            self.target_frame, self.robot_frame)
        translation, quaternion = self.listener.lookupTransform(
            self.target_frame, self.robot_frame, planning_stamp)
        yaw = validate_planar_transform(
            translation, quaternion, planning_stamp.to_sec(),
            rospy.Time.now().to_sec(), self.transform_max_age,
            self.future_tolerance, self.planarity_tolerance)
        return (
            _finite(translation[0], "robot x"),
            _finite(translation[1], "robot y"), yaw,
        )

    def _pose_message(self, candidate):
        message = PoseStamped()
        message.header.seq = candidate.source_key.seq
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.target_frame
        message.pose.position.x = candidate.x
        message.pose.position.y = candidate.y
        quaternion = tf.transformations.quaternion_from_euler(
            0.0, 0.0, candidate.yaw)
        message.pose.orientation.x = quaternion[0]
        message.pose.orientation.y = quaternion[1]
        message.pose.orientation.z = quaternion[2]
        message.pose.orientation.w = quaternion[3]
        return message

    def _path_length(self, poses):
        return sum(math.hypot(
            current[0] - previous[0], current[1] - previous[1],
        ) for previous, current in zip(poses[:-1], poses[1:]))

    def _fresh_costmap(self, input_received_at):
        with self.lock:
            grid = self.costmap
            received_at = self.costmap_received_at
            header_stamp = self.costmap_stamp
            now = rospy.Time.now()
            ready = grid is not None and costmap_is_ready(
                received_at.to_sec() if received_at is not None else None,
                now.to_sec(), input_received_at.to_sec(),
                self.costmap_max_age, self.costmap_settle_duration)
        if not ready:
            raise InvalidEvidence("COSTMAP_NOT_FRESH")
        if header_stamp is None:
            raise InvalidEvidence("COSTMAP_HEADER_STAMP_MISSING")
        validate_snapshot_time(
            header_stamp.to_sec(), now.to_sec(), self.costmap_max_age,
            self.future_tolerance, "costmap")
        return grid

    def _path_footprint_is_clear(self, grid, path, candidate):
        checked = 0
        for x, y, yaw in interpolate_plan_path(
                path, self.target_sweep_linear_step,
                self.target_sweep_angular_step):
            checked += 1
            clear, reason = candidate_is_clear(
                grid, self.footprint,
                replace(candidate, x=x, y=y, yaw=yaw),
                self.lethal_cost_threshold)
            if not clear:
                return False, "PATH_{}".format(reason), checked
        return True, "CLEAR", checked

    def _plan_pose(self, pose):
        if pose.header.frame_id.lstrip("/") != self.target_frame:
            raise InvalidEvidence("PLAN_POSE_FRAME_MISMATCH")
        position = pose.pose.position
        values = tuple(_finite(value, "plan position") for value in (
            position.x, position.y, position.z))
        orientation = pose.pose.orientation
        quaternion = (
            orientation.x, orientation.y, orientation.z, orientation.w,
        )
        yaw = validate_planar_quaternion(
            quaternion, self.planarity_tolerance, "plan pose")
        return (values[0], values[1], yaw)

    def _call_make_plan(self, request):
        result = queue.Queue(maxsize=1)

        def invoke():
            try:
                result.put((True, self.make_plan(request)))
            except Exception as error:
                result.put((False, error))

        worker = threading.Thread(target=invoke, name="m4_make_plan")
        worker.daemon = True
        worker.start()
        try:
            success, value = result.get(timeout=self.plan_call_timeout)
        except queue.Empty:
            raise rospy.ROSException("MAKE_PLAN_TIMEOUT")
        if not success:
            raise rospy.ROSException("MAKE_PLAN_FAILED:{}".format(value))
        return value

    def _candidate_evidence(self, candidate, brick_pose, current_pose,
                            uncertainty, input_received_at,
                            expected_task_center=None):
        manipulation = manipulation_metrics(
            candidate, brick_pose, self.arm_offset,
            self.manipulation_reach[0], self.manipulation_reach[1],
            self.manipulation_lateral_limit, uncertainty,
        )
        observability = observability_metrics(
            candidate, brick_pose, self.refine_forward_bounds,
            self.refine_lateral_limit, uncertainty,
        )
        initial_turn = abs(normalize_angle(candidate.yaw - current_pose[2]))
        supported = candidate_bearing_is_supported(
            candidate, current_pose, self.direct_drive_bearing_limit,
            self.heading_gate_entry_bearing)
        if not supported:
            return CandidateEvidence(
                candidate, None, "NOT_CHECKED", None, None, initial_turn,
                None, "NOT_CHECKED", manipulation, observability,
                navigation_supported=False,
                navigation_reason="DWA_LATERAL_BEARING")

        grid = self._fresh_costmap(input_received_at)
        clear, footprint_reason = candidate_is_clear(
            grid, self.footprint, candidate, self.lethal_cost_threshold)
        if not clear:
            return CandidateEvidence(
                candidate, False, footprint_reason, None, None, initial_turn,
                None, "NOT_CHECKED", manipulation, observability)

        start = self._pose_message(type("Current", (), {
            "x": current_pose[0], "y": current_pose[1],
            "yaw": current_pose[2], "source_key": candidate.source_key,
        })())
        goal = self._pose_message(candidate)
        response = self._call_make_plan(GetPlanRequest(
            start=start, goal=goal, tolerance=self.plan_tolerance))
        if not response.plan.poses:
            return CandidateEvidence(
                candidate, True, "CLEAR", False, None, initial_turn,
                None, "NOT_CHECKED", manipulation, observability,
                plan_reason="NO_GLOBAL_PLAN")

        try:
            validate_optional_path_frame(
                response.plan.header.frame_id, self.target_frame)
            raw_path = tuple(self._plan_pose(pose)
                             for pose in response.plan.poses)
            path = validate_plan_geometry(
                raw_path, current_pose,
                (candidate.x, candidate.y, candidate.yaw),
                self.plan_start_position_tolerance,
                self.plan_endpoint_position_tolerance,
                self.plan_endpoint_yaw_tolerance)
        except (InvalidEvidence, TypeError, ValueError) as error:
            return CandidateEvidence(
                candidate, True, "CLEAR", False, None, initial_turn,
                None, "NOT_CHECKED", manipulation, observability,
                plan_reason="INVALID_PLAN:{}".format(error))
        # make_plan may have consumed most of the freshness budget. Reacquire
        # the newest admissible snapshot and sweep every interpolated pose,
        # including validate_plan_geometry's exact terminal translation/turn.
        grid = self._fresh_costmap(input_received_at)
        path_clear, path_reason, _path_checked = \
            self._path_footprint_is_clear(grid, path, candidate)
        target_clear, target_reason, _checked = path_sweep_avoids_target(
            path, self.footprint, brick_pose,
            self.brick_length, self.brick_width,
            self.target_safety_padding, self.target_sweep_linear_step,
            self.target_sweep_angular_step,
        )
        aerial = None
        if self.m5_task_aware and path_clear and target_clear and \
                manipulation.reachable and observability.observable:
            aerial = self._evaluate_aerial_path(
                path, brick_pose, expected_task_center, wait_for_pair=False)
        return CandidateEvidence(
            candidate=candidate,
            footprint_clear=path_clear,
            footprint_reason=path_reason,
            plan_available=True,
            path_length=self._path_length(path),
            initial_turn=initial_turn,
            target_sweep_clear=target_clear,
            target_sweep_reason=target_reason,
            manipulation=manipulation,
            observability=observability,
            plan_reason="VALIDATED",
            validated_path=path,
            aerial=aerial,
        )

    @staticmethod
    def _evaluated_document(evaluated):
        document = {
            "id": evaluated.candidate.identifier,
            "pose": {
                "x": evaluated.candidate.x,
                "y": evaluated.candidate.y,
                "yaw": evaluated.candidate.yaw,
            },
            "heading_source": evaluated.candidate.heading_source,
            "work_distance": evaluated.candidate.work_distance,
            "priority": evaluated.candidate.priority,
            "feasible": evaluated.feasible,
            "score": evaluated.score,
            "base_score": evaluated.base_score,
            "aerial_adjustment": evaluated.aerial_adjustment,
            "final_score": evaluated.final_score,
            "rejection_reasons": list(evaluated.rejection_reasons),
            "score_components": evaluated.score_components,
            "navigation_reason": evaluated.evidence.navigation_reason,
            "footprint_reason": evaluated.evidence.footprint_reason,
            "plan_reason": evaluated.evidence.plan_reason,
            "target_sweep_reason": evaluated.evidence.target_sweep_reason,
        }
        if evaluated.evidence.manipulation is not None:
            document["manipulation"] = asdict(evaluated.evidence.manipulation)
        if evaluated.evidence.observability is not None:
            document["observability"] = asdict(evaluated.evidence.observability)
        if evaluated.evidence.path_length is not None:
            document["path_length"] = evaluated.evidence.path_length
        if evaluated.evidence.aerial is not None:
            document["aerial"] = asdict(evaluated.evidence.aerial)
        else:
            document["aerial"] = {
                "state": "NOT_EVALUATED_GROUND_REJECTED",
                "reason": "GROUND_HARD_GATE",
                "hard_reject": False,
            }
        return document

    def _publish_markers(self, selection):
        markers = []
        selected_id = (selection.selected.candidate.identifier
                       if selection.selected is not None else None)
        stamp = rospy.Time.now()
        for index, evaluated in enumerate(selection.evaluated):
            arrow = Marker()
            arrow.header.frame_id = self.target_frame
            arrow.header.stamp = stamp
            arrow.ns = "m4_task_candidates"
            arrow.id = index * 2
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose = self._pose_message(evaluated.candidate).pose
            arrow.scale.x = 0.45
            arrow.scale.y = 0.07
            arrow.scale.z = 0.07
            arrow.color.a = 0.9
            if evaluated.candidate.identifier == selected_id:
                arrow.color.g = 1.0
            elif evaluated.feasible:
                arrow.color.b = 1.0
            else:
                arrow.color.r = 1.0
            markers.append(arrow)

            label = Marker()
            label.header = arrow.header
            label.ns = "m4_task_candidate_labels"
            label.id = index * 2 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose = arrow.pose
            label.pose.position.z = 0.55
            label.scale.z = 0.12
            label.color.r = arrow.color.r
            label.color.g = arrow.color.g
            label.color.b = arrow.color.b
            label.color.a = 1.0
            detail = ("{:.3f}".format(evaluated.score)
                      if evaluated.score is not None else
                      evaluated.rejection_reasons[0])
            label.text = "{} {}".format(evaluated.candidate.identifier, detail)
            markers.append(label)
        self.markers.publish(MarkerArray(markers=markers))

    def _process(self, key, pose_item, quality):
        message, brick_pose, brick_z, input_received_at, _wall = pose_item
        try:
            if not self._wait_ready(input_received_at):
                self._publish_status("REJECTED", "NAVIGATION_NOT_READY", key)
                return
            expected_task_center = None
            if self.m5_task_aware:
                expected_task_center = \
                    self._brick_task_center_at_measurement(message)
                # Establish an exact, fresh map/status pair before spending
                # time on candidate RPCs. Every candidate and final publish
                # still reacquire and revalidate the newest pair.
                self._wait_aerial_snapshot(expected_task_center)
            current_pose = self._robot_pose()
            candidates = generate_candidates(
                brick_pose, current_pose, key, self.work_distance,
                self.arm_offset, self.radial_count)
            uncertainty = max(
                self.uncertainty_floor, quality["position_spread"])
            evidences = tuple(self._candidate_evidence(
                candidate, brick_pose, current_pose, uncertainty,
                input_received_at, expected_task_center)
                for candidate in candidates)
            selection = select_candidate(
                evidences, self.weights, self.path_length_scale,
                require_aerial=self.m5_task_aware)
            audit = {
                "state": selection.state,
                "reason": selection.reason,
                "target_frame": self.target_frame,
                "decision_mode": self.decision_mode,
                "aerial_frame": self.aerial_frame if self.m5_task_aware else None,
                "brick_pose": {
                    "x": brick_pose[0], "y": brick_pose[1],
                    "z": brick_z, "yaw": brick_pose[2],
                },
                "quality": quality,
                "position_uncertainty": uncertainty,
                "candidate_count": len(selection.evaluated),
                "feasible_candidate_count": sum(
                    item.feasible for item in selection.evaluated),
                "candidates": [self._evaluated_document(item)
                               for item in selection.evaluated],
                "status_ros_time": rospy.Time.now().to_sec(),
                "status_wall_time": time.time(),
            }
            audit.update(_key_document(key))
            if selection.selected is not None:
                audit["selected_candidate"] = self._evaluated_document(
                    selection.selected)

            if selection.selected is None:
                self._publish_json(self.feasibility, audit)
                self._publish_markers(selection)
                self._publish_status(
                    "REJECTED", "NO_TASK_FEASIBLE_CANDIDATE", key,
                    candidate_count=len(selection.evaluated),
                    rejected_candidates=audit["candidates"])
                return

            selected = selection.selected.candidate
            revalidation_pose = self._robot_pose()
            revalidation = select_candidate((self._candidate_evidence(
                selected, brick_pose, revalidation_pose, uncertainty,
                input_received_at, expected_task_center),),
                self.weights, self.path_length_scale,
                require_aerial=self.m5_task_aware)
            audit["revalidation_robot_pose"] = {
                "x": revalidation_pose[0], "y": revalidation_pose[1],
                "yaw": revalidation_pose[2],
            }
            audit["selected_revalidation"] = self._evaluated_document(
                revalidation.evaluated[0])
            if revalidation.selected is None:
                audit["state"] = "REJECTED"
                audit["reason"] = "SELECTED_REVALIDATION_FAILED"
                self._publish_json(self.feasibility, audit)
                self._publish_markers(selection)
                self._publish_status(
                    "REJECTED", "SELECTED_REVALIDATION_FAILED", key,
                    candidate_id=selected.identifier,
                    revalidation=audit["selected_revalidation"])
                return
            self._publish_json(self.feasibility, audit)
            self._publish_markers(selection)
            approach = self._pose_message(selected)
            self.output.publish(approach)
            self._publish_status(
                "APPROACH_GENERATED", "TASK_FEASIBLE", key,
                candidate_id=selected.identifier,
                candidate_count=len(selection.evaluated),
                feasible_candidate_count=audit["feasible_candidate_count"],
                score=selection.selected.score)
            goal = MoveBaseGoal(target_pose=approach)
            self._publish_status(
                "NAVIGATING", "TASK_AWARE_CANDIDATE", key,
                candidate_id=selected.identifier)
            self.active_goal = True
            self.move_base.send_goal(goal)
            if not self.move_base.wait_for_result(
                    rospy.Duration(self.navigation_timeout)):
                self.move_base.cancel_goal()
                self.active_goal = False
                self._publish_status(
                    "NAVIGATION_FAILED", "TIMEOUT", key,
                    candidate_id=selected.identifier)
                return
            self.active_goal = False
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                self._publish_status(
                    "ARRIVED", "TASK_AWARE_CANDIDATE", key,
                    candidate_id=selected.identifier)
            else:
                self._publish_status(
                    "NAVIGATION_FAILED", "ACTION_STATE_{}".format(state), key,
                    candidate_id=selected.identifier)
        except AerialSnapshotError as error:
            rospy.logerr("[M5_EVIDENCE] processing failed: %s", error)
            failure = {
                "state": "REJECTED",
                "reason": error.reason,
                "detail": error.detail,
                "decision_mode": self.decision_mode,
                "status_ros_time": rospy.Time.now().to_sec(),
                "status_wall_time": time.time(),
            }
            failure.update(_key_document(key))
            self._publish_json(self.feasibility, failure)
            self._publish_status(
                "REJECTED", error.reason, key, detail=error.detail,
                decision_mode=self.decision_mode)
        except (InvalidEvidence, rospy.ROSException, tf.Exception,
                TypeError, ValueError) as error:
            rospy.logerr("[M4_APPROACH] processing failed: %s", error)
            self._publish_status(
                "REJECTED", "PROCESSING_ERROR", key, detail=str(error))
        finally:
            with self.lock:
                self.active = False

    def _shutdown(self):
        if self.active_goal:
            try:
                self.move_base.cancel_goal()
            except Exception:
                pass


if __name__ == "__main__":
    rospy.init_node("task_aware_approach")
    TaskAwareApproachNode()
    rospy.spin()
