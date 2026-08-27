#!/usr/bin/env python3
"""Sampled reachability/IK base placement with frozen Ground safety authority."""

import copy
import json
import math
import pathlib
import threading
import time

import actionlib
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan, GetPlanRequest
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from bunker_navigation.approach_pose import (
    candidate_bearing_is_supported,
    candidate_is_clear,
    path_sweep_avoids_target,
)
from bunker_navigation.costmap_sweep import (
    CostmapGrid,
    _footprint_cost,
    _transform_footprint,
    pad_footprint,
)
from bunker_navigation.heading_gate import normalize_angle
from irm_base_placement.model import (
    generate_candidates,
    kinematic_identity,
    load_reachability_map,
    rank_feasible,
)


def _finite(value):
    return math.isfinite(float(value))


def _yaw(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not all(_finite(value) for value in values):
        raise ValueError("quaternion is not finite")
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-9 or abs(norm - 1.0) > 1e-3:
        raise ValueError("quaternion is not unit length")
    roll, pitch, yaw = tf.transformations.euler_from_quaternion(
        tuple(value / norm for value in values))
    if abs(roll) > 1e-3 or abs(pitch) > 1e-3:
        raise ValueError("pose is not planar")
    return normalize_angle(yaw)


def _interpolate(path, linear_step, angular_step):
    result = [path[0]]
    for start, end in zip(path[:-1], path[1:]):
        distance = math.hypot(end[0] - start[0], end[1] - start[1])
        rotation = normalize_angle(end[2] - start[2])
        count = max(1, int(math.ceil(max(
            distance / linear_step, abs(rotation) / angular_step))))
        for index in range(1, count + 1):
            ratio = index / float(count)
            result.append((
                start[0] + ratio * (end[0] - start[0]),
                start[1] + ratio * (end[1] - start[1]),
                normalize_angle(start[2] + ratio * rotation),
            ))
    return tuple(result)


class RbpBasePlacementNode:
    def __init__(self):
        self.target_frame = rospy.get_param("~target_frame", "odom").lstrip("/")
        self.robot_frame = rospy.get_param("~robot_frame", "base_link").lstrip("/")
        self.minimum_reachability = float(rospy.get_param(
            "~minimum_reachability", 0.03125))
        self.arm_mount = tuple(float(item) for item in rospy.get_param(
            "~arm_mount", [0.15, 0.0]))
        self.costmap_max_age = float(rospy.get_param("~costmap_max_age", 1.0))
        self.costmap_future_tolerance = float(rospy.get_param(
            "~costmap_future_tolerance", 0.05))
        self.costmap_settle_duration = float(rospy.get_param(
            "~costmap_settle_duration", 0.8))
        self.input_wait_timeout = float(rospy.get_param(
            "~input_wait_timeout", 10.0))
        self.plan_service_timeout = float(rospy.get_param(
            "~plan_service_timeout", 3.0))
        self.plan_tolerance = float(rospy.get_param("~plan_tolerance", 0.05))
        self.plan_start_tolerance = float(rospy.get_param(
            "~plan_start_tolerance", 0.15))
        self.plan_goal_tolerance = float(rospy.get_param(
            "~plan_goal_tolerance", 0.08))
        self.plan_goal_yaw_tolerance = float(rospy.get_param(
            "~plan_goal_yaw_tolerance", 0.20))
        self.path_linear_step = float(rospy.get_param(
            "~path_linear_step", 0.025))
        self.path_angular_step = float(rospy.get_param(
            "~path_angular_step", 0.025))
        self.navigation_timeout = float(rospy.get_param(
            "~navigation_timeout", 90.0))
        self.lethal_cost_threshold = int(rospy.get_param(
            "~lethal_cost_threshold", 100))
        self.direct_drive_bearing_limit = math.radians(float(rospy.get_param(
            "~direct_drive_bearing_limit_deg", 30.0)))
        self.heading_gate_entry_bearing = math.radians(float(rospy.get_param(
            "/heading_gate/entry_bearing_deg", 100.0)))
        self.brick_length = float(rospy.get_param("~brick_length", 0.240))
        self.brick_width = float(rospy.get_param("~brick_width", 0.053))
        self.target_safety_padding = float(rospy.get_param(
            "~target_safety_padding", 0.03))
        footprint = rospy.get_param(
            "~footprint", [[-0.50, -0.37], [-0.50, 0.37],
                           [0.50, 0.37], [0.50, -0.37]])
        self.footprint = pad_footprint(
            [(float(item[0]), float(item[1])) for item in footprint],
            float(rospy.get_param("~footprint_padding", 0.02)))

        robot_description = rospy.get_param("/robot_description")
        identity = kinematic_identity(
            robot_description, "aubo_i5_base_link", "gripper_tcp_link")
        map_path = rospy.get_param("~reachability_map", "")
        if not map_path:
            raise ValueError("reachability_map is required")
        self.reachability = load_reachability_map(
            pathlib.Path(map_path), identity)

        self.listener = tf.TransformListener()
        self.move_base = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        service_name = rospy.get_param(
            "~make_plan_service", "/move_base/make_plan")
        self.make_plan = rospy.ServiceProxy(service_name, GetPlan)
        self.output = rospy.Publisher(
            rospy.get_param("~output_topic", "/bunker/approach_pose"),
            PoseStamped, queue_size=1, latch=True)
        self.status = rospy.Publisher(
            rospy.get_param("~status_topic", "/bunker/approach_status"),
            String, queue_size=10, latch=True)
        self.markers = rospy.Publisher(
            rospy.get_param("~marker_topic", "/rbp/reachability_markers"),
            MarkerArray, queue_size=1, latch=True)
        self.lock = threading.RLock()
        self.costmap = None
        self.costmap_metadata = None
        self.active = False
        self.last_audit = None
        rospy.Subscriber(
            rospy.get_param("~costmap_topic",
                            "/move_base/global_costmap/costmap"),
            OccupancyGrid, self._costmap_callback, queue_size=1)
        rospy.Subscriber(
            rospy.get_param("~input_topic",
                            "/m2/approach_known_brick_pose"),
            PoseStamped, self._brick_callback, queue_size=1)
        self._publish_status(
            "READY", map_sha256=self.reachability.document_sha256,
            kinematic_sha256=self.reachability.kinematic_sha256,
            map_sample_count=len(self.reachability.samples))

    def _publish_status(self, state, reason="", **values):
        payload = {
            "baseline": "rbp",
            "state": state,
            "reason": reason,
            "stamp": rospy.Time.now().to_sec(),
            "map_sha256": self.reachability.document_sha256,
            "kinematic_sha256": self.reachability.kinematic_sha256,
        }
        payload.update(values)
        self.status.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[RBP] %s", json.dumps(payload, sort_keys=True))

    def _costmap_callback(self, message):
        try:
            frame = message.header.frame_id.lstrip("/")
            stamp = message.header.stamp.to_sec()
            now = rospy.Time.now().to_sec()
            if frame != self.target_frame or stamp <= 0.0 or \
                    stamp - now > self.costmap_future_tolerance:
                return
            origin = message.info.origin
            if abs(origin.position.z) > 1e-6 or abs(_yaw(origin.orientation)) > 1e-6:
                return
            grid = CostmapGrid(
                message.info.width, message.info.height,
                message.info.resolution, origin.position.x,
                origin.position.y, message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.costmap = grid
            self.costmap_metadata = {
                "header_stamp": stamp,
                "received_stamp": now,
                "frame": frame,
            }

    def _fresh_costmap(self, input_received=None):
        with self.lock:
            grid = self.costmap
            metadata = copy.deepcopy(self.costmap_metadata)
        if grid is None or metadata is None:
            return None
        now = rospy.Time.now().to_sec()
        header_age = now - metadata["header_stamp"]
        receipt_age = now - metadata["received_stamp"]
        if (header_age < -self.costmap_future_tolerance or
                receipt_age < -self.costmap_future_tolerance or
                header_age > self.costmap_max_age or
                receipt_age > self.costmap_max_age):
            return None
        if input_received is not None and metadata["received_stamp"] < \
                input_received + self.costmap_settle_duration:
            return None
        return grid, metadata

    def _brick_callback(self, message):
        with self.lock:
            if self.active:
                self._publish_status("REJECTED", "BUSY")
                return
            self.active = True
        worker = threading.Thread(
            target=self._process, args=(copy.deepcopy(message),
                                        rospy.Time.now().to_sec()))
        worker.daemon = True
        worker.start()

    def _wait_ready(self, received):
        deadline = time.monotonic() + self.input_wait_timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self._fresh_costmap(received) is not None and \
                    self.move_base.wait_for_server(rospy.Duration(0.1)):
                try:
                    rospy.wait_for_service(self.make_plan.resolved_name,
                                           timeout=0.1)
                    return True
                except rospy.ROSException:
                    pass
            rospy.rostime.wallsleep(0.05)
        return False

    def _robot_pose(self):
        self.listener.waitForTransform(
            self.target_frame, self.robot_frame, rospy.Time(0),
            rospy.Duration(2.0))
        translation, quaternion = self.listener.lookupTransform(
            self.target_frame, self.robot_frame, rospy.Time(0))
        yaw = tf.transformations.euler_from_quaternion(quaternion)[2]
        values = (translation[0], translation[1], yaw)
        if not all(_finite(item) for item in values):
            raise ValueError("robot pose is not finite")
        return values

    def _transform_brick(self, message):
        if not message.header.frame_id or message.header.stamp.is_zero():
            raise ValueError("brick pose frame/stamp is invalid")
        if message.header.frame_id.lstrip("/") == self.target_frame:
            transformed = message
        else:
            self.listener.waitForTransform(
                self.target_frame, message.header.frame_id,
                message.header.stamp, rospy.Duration(2.0))
            transformed = self.listener.transformPose(self.target_frame, message)
        values = (transformed.pose.position.x,
                  transformed.pose.position.y, _yaw(transformed.pose.orientation))
        if not all(_finite(item) for item in values):
            raise ValueError("brick pose is not finite")
        return transformed, values

    def _pose_message(self, candidate, stamp=None):
        message = PoseStamped()
        message.header.frame_id = self.target_frame
        message.header.stamp = stamp or rospy.Time.now()
        message.pose.position.x = candidate.x
        message.pose.position.y = candidate.y
        quaternion = tf.transformations.quaternion_from_euler(
            0.0, 0.0, candidate.yaw)
        (message.pose.orientation.x, message.pose.orientation.y,
         message.pose.orientation.z, message.pose.orientation.w) = quaternion
        return message

    def _bounded_plan(self, request):
        result = []
        failure = []

        def invoke():
            try:
                result.append(self.make_plan(request))
            except Exception as error:  # rospy transport exception hierarchy
                failure.append(error)
        worker = threading.Thread(target=invoke)
        worker.daemon = True
        worker.start()
        worker.join(self.plan_service_timeout)
        if worker.is_alive():
            raise RuntimeError("MAKE_PLAN_TIMEOUT")
        if failure:
            raise RuntimeError("MAKE_PLAN_FAILED: {}".format(failure[0]))
        return result[0]

    def _validate_plan(self, response, start, candidate):
        envelope = response.plan.header.frame_id.lstrip("/")
        if envelope and envelope != self.target_frame:
            raise ValueError("PLAN_FRAME_MISMATCH")
        path = []
        for item in response.plan.poses:
            if item.header.frame_id.lstrip("/") != self.target_frame:
                raise ValueError("PLAN_POSE_FRAME_MISMATCH")
            path.append((item.pose.position.x, item.pose.position.y,
                         _yaw(item.pose.orientation)))
        if not path or not all(_finite(value) for pose in path for value in pose):
            raise ValueError("PLAN_EMPTY_OR_NONFINITE")
        if math.hypot(path[0][0] - start[0], path[0][1] - start[1]) > \
                self.plan_start_tolerance:
            raise ValueError("PLAN_START_MISMATCH")
        if math.hypot(path[-1][0] - candidate.x,
                      path[-1][1] - candidate.y) > self.plan_goal_tolerance:
            raise ValueError("PLAN_GOAL_POSITION_MISMATCH")
        if abs(normalize_angle(path[-1][2] - candidate.yaw)) > \
                self.plan_goal_yaw_tolerance:
            raise ValueError("PLAN_GOAL_YAW_MISMATCH")
        return ((start[0], start[1], start[2]),) + tuple(path) + (
            (candidate.x, candidate.y, candidate.yaw),)

    def _path_costmap_clear(self, grid, path):
        checked = 0
        for x, y, yaw in _interpolate(
                path, self.path_linear_step, self.path_angular_step):
            checked += 1
            vertices = _transform_footprint(self.footprint, x, y, yaw)
            reason = _footprint_cost(
                grid, vertices, self.lethal_cost_threshold)
            if reason != "CLEAR":
                return False, "PATH_" + reason, checked
        return True, "CLEAR", checked

    @staticmethod
    def _path_length(path):
        return sum(math.hypot(end[0] - start[0], end[1] - start[1])
                   for start, end in zip(path[:-1], path[1:]))

    def _evaluate(self, candidates, current, brick):
        feasible = []
        audit = []
        for candidate in candidates:
            record = {
                "id": candidate.identifier,
                "pose": [candidate.x, candidate.y, candidate.yaw],
                "arm_target": [candidate.target_x, candidate.target_y,
                               candidate.relative_tool_yaw],
                "reachability": candidate.reachability,
                "joint_margin": candidate.joint_margin,
            }
            if not candidate_bearing_is_supported(
                    candidate, current, self.direct_drive_bearing_limit,
                    self.heading_gate_entry_bearing):
                record["rejection_reason"] = "DWA_LATERAL_BEARING"
                audit.append(record)
                continue
            snapshot = self._fresh_costmap()
            if snapshot is None:
                raise RuntimeError("COSTMAP_STALE_DURING_EVALUATION")
            grid = snapshot[0]
            clear, reason = candidate_is_clear(
                grid, self.footprint, candidate, self.lethal_cost_threshold)
            if not clear:
                record["rejection_reason"] = "GOAL_" + reason
                audit.append(record)
                continue
            start = self._pose_message(type("Start", (), {
                "x": current[0], "y": current[1], "yaw": current[2]})())
            goal = self._pose_message(candidate)
            response = self._bounded_plan(GetPlanRequest(
                start=start, goal=goal, tolerance=self.plan_tolerance))
            try:
                path = self._validate_plan(response, current, candidate)
            except ValueError as error:
                record["rejection_reason"] = str(error)
                audit.append(record)
                continue
            clear, reason, checked = self._path_costmap_clear(grid, path)
            record["path_sweep_checked_poses"] = checked
            if not clear:
                record["rejection_reason"] = reason
                audit.append(record)
                continue
            clear, reason, target_checked = path_sweep_avoids_target(
                path, self.footprint, brick, self.brick_length,
                self.brick_width, self.target_safety_padding,
                self.path_linear_step, self.path_angular_step)
            record["target_sweep_checked_poses"] = target_checked
            if not clear:
                record["rejection_reason"] = reason
                audit.append(record)
                continue
            length = self._path_length(path)
            initial_turn = abs(normalize_angle(candidate.yaw - current[2]))
            record.update({"rejection_reason": "", "path_length": length,
                           "initial_turn": initial_turn})
            audit.append(record)
            feasible.append((candidate, length, initial_turn))
        return rank_feasible(feasible), audit

    def _visualize(self, candidates, audit, selected_id, brick_pose):
        markers = []
        stamp = rospy.Time.now()
        outcome = {item["id"]: item for item in audit}
        for index, candidate in enumerate(candidates):
            marker = Marker()
            marker.header.frame_id = self.target_frame
            marker.header.stamp = stamp
            marker.ns = "rbp_candidates"
            marker.id = index
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose = self._pose_message(candidate, stamp).pose
            marker.scale.x = 0.55
            marker.scale.y = 0.08
            marker.scale.z = 0.08
            marker.color.a = 0.85
            rejected = bool(outcome[candidate.identifier]["rejection_reason"])
            if candidate.identifier == selected_id:
                marker.color.g = 1.0
            elif rejected:
                marker.color.r = 1.0
            else:
                marker.color.r = 0.9
                marker.color.g = 0.7
            markers.append(marker)
        brick = Marker()
        brick.header.frame_id = self.target_frame
        brick.header.stamp = stamp
        brick.ns = "rbp_target"
        brick.id = 10000
        brick.type = Marker.CUBE
        brick.action = Marker.ADD
        brick.pose.position.x = brick_pose[0]
        brick.pose.position.y = brick_pose[1]
        brick.pose.position.z = 0.0575
        quaternion = tf.transformations.quaternion_from_euler(
            0.0, 0.0, brick_pose[2])
        (brick.pose.orientation.x, brick.pose.orientation.y,
         brick.pose.orientation.z, brick.pose.orientation.w) = quaternion
        brick.scale.x, brick.scale.y, brick.scale.z = 0.240, 0.053, 0.115
        brick.color.r, brick.color.g, brick.color.a = 0.85, 0.15, 0.9
        markers.append(brick)
        self.markers.publish(MarkerArray(markers=markers))

    def _process(self, message, received):
        try:
            if not self._wait_ready(received):
                self._publish_status("REJECTED", "NAVIGATION_NOT_READY")
                return
            _, brick = self._transform_brick(message)
            current = self._robot_pose()
            candidates = generate_candidates(
                brick, self.reachability, self.arm_mount,
                self.minimum_reachability)
            ranked, audit = self._evaluate(candidates, current, brick)
            if not ranked:
                self._visualize(candidates, audit, "", brick)
                self._publish_status(
                    "REJECTED", "NO_SAFE_RBP_CANDIDATE",
                    candidate_count=len(candidates),
                    safe_candidate_count=0, candidates=audit)
                return
            selected = ranked[0][0]
            revalidation_pose = self._robot_pose()
            revalidated, revalidation_audit = self._evaluate(
                (selected,), revalidation_pose, brick)
            if not revalidated:
                self._visualize(candidates, audit, "", brick)
                self._publish_status(
                    "REJECTED", "CANDIDATE_INVALIDATED_ON_REVALIDATION",
                    candidate_count=len(candidates),
                    safe_candidate_count=0, candidates=audit,
                    revalidation=revalidation_audit)
                return
            selected, path_length, initial_turn = revalidated[0]
            selected_record = copy.deepcopy(revalidation_audit[0])
            selected_record["revalidated"] = True
            selected_record["revalidation_robot_pose"] = list(
                revalidation_pose)
            audit = [selected_record if item["id"] == selected.identifier
                     else item for item in audit]
            self.last_audit = {
                "candidate_count": len(candidates),
                "safe_candidate_count": len(ranked),
                "selected_candidate": copy.deepcopy(selected_record),
                "candidates": copy.deepcopy(audit),
            }
            self._visualize(candidates, audit, selected.identifier, brick)
            approach = self._pose_message(selected)
            self.output.publish(approach)
            self._publish_status(
                "APPROACH_GENERATED", candidate_id=selected.identifier,
                plan_length=path_length, initial_turn=initial_turn,
                **self.last_audit)
            goal = MoveBaseGoal(target_pose=approach)
            self._publish_status(
                "NAVIGATING", candidate_id=selected.identifier,
                **self.last_audit)
            self.move_base.send_goal(goal)
            if not self.move_base.wait_for_result(
                    rospy.Duration(self.navigation_timeout)):
                self.move_base.cancel_goal()
                self._publish_status(
                    "NAVIGATION_FAILED", "TIMEOUT", **self.last_audit)
                return
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                self._publish_status(
                    "ARRIVED", candidate_id=selected.identifier,
                    **self.last_audit)
            else:
                self._publish_status(
                    "NAVIGATION_FAILED", "ACTION_STATE_{}".format(state),
                    **self.last_audit)
        except Exception as error:
            rospy.logerr("[RBP] processing failed: %s", error)
            self._publish_status("REJECTED", "PROCESSING_ERROR",
                                 detail=str(error))
        finally:
            with self.lock:
                self.active = False


if __name__ == "__main__":
    rospy.init_node("rbp_base_placement")
    RbpBasePlacementNode()
    rospy.spin()
