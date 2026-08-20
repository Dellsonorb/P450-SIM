#!/usr/bin/env python3
"""Read-only dense feasibility probe for one frozen Ground scene."""

from dataclasses import asdict, replace
import json
import math
import pathlib
import queue
import threading
import time

import rospy
import tf
from bunker_navigation.approach_pose import (
    candidate_bearing_is_supported,
    candidate_is_clear,
    path_sweep_avoids_target,
)
from bunker_navigation.costmap_sweep import CostmapGrid, pad_footprint
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan, GetPlanRequest

from task_aware_approach.dense_sweep import (
    DenseSweepSpec,
    generate_dense_candidates,
    summarize_dense_sweep,
)
from task_aware_approach.feasibility import (
    InvalidEvidence,
    interpolate_plan_path,
    manipulation_metrics,
    observability_metrics,
    validate_costmap_metadata,
    validate_optional_path_frame,
    validate_plan_geometry,
    validate_planar_quaternion,
    validate_planar_transform,
    validate_snapshot_time,
)
from task_aware_approach.model import MeasurementKey


def _finite(value, name):
    converted = float(value)
    if not math.isfinite(converted):
        raise ValueError(name + " must be finite")
    return converted


def _model_document(response):
    orientation = response.pose.orientation
    quaternion = (orientation.x, orientation.y,
                  orientation.z, orientation.w)
    return {
        "success": bool(response.success),
        "position": [response.pose.position.x, response.pose.position.y,
                     response.pose.position.z],
        "orientation": list(quaternion),
        "yaw": tf.transformations.euler_from_quaternion(quaternion)[2],
        "linear_speed": math.sqrt(
            response.twist.linear.x ** 2 + response.twist.linear.y ** 2 +
            response.twist.linear.z ** 2),
        "angular_speed": math.sqrt(
            response.twist.angular.x ** 2 + response.twist.angular.y ** 2 +
            response.twist.angular.z ** 2),
        "status_message": response.status_message,
    }


class DenseFeasibilitySweepNode:
    def __init__(self):
        self.output_file = pathlib.Path(rospy.get_param("~output_file"))
        self.scenario_id = rospy.get_param("~scenario_id")
        self.target_frame = rospy.get_param("~target_frame", "odom").lstrip("/")
        self.robot_frame = rospy.get_param("~robot_frame", "base_link").lstrip("/")
        self.costmap_topic = rospy.get_param(
            "~costmap_topic", "/move_base/global_costmap/costmap")
        self.make_plan_service = rospy.get_param(
            "~make_plan_service", "/move_base/make_plan")
        self.brick_pose = tuple(float(value) for value in rospy.get_param(
            "~brick_pose"))
        self.obstacle_model = rospy.get_param("~obstacle_model")
        self.obstacle_pose = tuple(float(value) for value in rospy.get_param(
            "~obstacle_pose"))
        self.obstacle_size = tuple(float(value) for value in rospy.get_param(
            "~obstacle_size"))
        self.model_names = ("bunker_aubo", "brick", self.obstacle_model)

        raw_footprint = tuple(tuple(float(value) for value in point)
                              for point in rospy.get_param("~footprint"))
        self.footprint_padding = float(rospy.get_param(
            "~footprint_padding", 0.02))
        self.footprint = tuple(tuple(point) for point in pad_footprint(
            raw_footprint, self.footprint_padding))
        self.lethal_cost_threshold = int(rospy.get_param(
            "~lethal_cost_threshold", 100))
        self.arm_offset = tuple(float(value) for value in rospy.get_param(
            "~arm_offset", [0.15, 0.0]))
        self.manipulation_reach = tuple(float(value) for value in rospy.get_param(
            "~manipulation_reach", [0.64, 0.88]))
        self.manipulation_lateral_limit = float(rospy.get_param(
            "~manipulation_lateral_limit", 0.12))
        self.refine_forward_bounds = tuple(float(value) for value in rospy.get_param(
            "~refine_forward_bounds", [0.75, 0.86]))
        self.refine_lateral_limit = float(rospy.get_param(
            "~refine_lateral_limit", 0.09))
        self.position_uncertainty = float(rospy.get_param(
            "~position_uncertainty_floor", 0.005))
        self.brick_length = float(rospy.get_param("~brick_length", 0.24))
        self.brick_width = float(rospy.get_param("~brick_width", 0.115))
        self.target_safety_padding = float(rospy.get_param(
            "~target_safety_padding", 0.03))
        self.linear_step = float(rospy.get_param(
            "~target_sweep_linear_step", 0.025))
        self.angular_step = float(rospy.get_param(
            "~target_sweep_angular_step", 0.025))
        self.plan_tolerance = float(rospy.get_param("~plan_tolerance", 0.05))
        self.plan_start_tolerance = float(rospy.get_param(
            "~plan_start_position_tolerance", 0.15))
        self.plan_endpoint_tolerance = float(rospy.get_param(
            "~plan_endpoint_position_tolerance", 0.05))
        self.plan_yaw_tolerance = float(rospy.get_param(
            "~plan_endpoint_yaw_tolerance", 0.35))
        self.planarity_tolerance = float(rospy.get_param(
            "~planarity_tolerance", 0.05))
        self.costmap_max_age = float(rospy.get_param("~costmap_max_age", 1.0))
        self.future_tolerance = float(rospy.get_param("~future_tolerance", 0.05))
        self.transform_max_age = float(rospy.get_param(
            "~transform_max_age", 0.5))
        self.tf_timeout = float(rospy.get_param("~tf_timeout", 2.0))
        self.plan_call_timeout = float(rospy.get_param(
            "~plan_call_timeout", 3.0))
        self.wait_timeout = float(rospy.get_param("~wait_timeout", 60.0))
        self.direct_drive_bearing_limit = math.radians(float(rospy.get_param(
            "~direct_drive_bearing_limit_deg", 30.0)))
        self.heading_gate_entry_bearing = math.radians(float(rospy.get_param(
            "~heading_gate_entry_bearing_deg", 100.0)))
        self.spec = DenseSweepSpec(
            bearing_step_deg=float(rospy.get_param(
                "~dense_bearing_step_deg", 5.0)),
            center_distances=tuple(float(value) for value in rospy.get_param(
                "~dense_center_distances", [0.79, 0.805, 0.82, 0.835, 0.85])),
            yaw_offsets_deg=tuple(float(value) for value in rospy.get_param(
                "~dense_yaw_offsets_deg", [-5.0, 0.0, 5.0])),
        )
        self.spec.validate()

        self.lock = threading.RLock()
        self.costmap = None
        self.costmap_stamp = None
        self.costmap_received_wall = None
        self.listener = tf.TransformListener()
        self.make_plan = rospy.ServiceProxy(self.make_plan_service, GetPlan)
        self.get_model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState)
        self.subscriber = rospy.Subscriber(
            self.costmap_topic, OccupancyGrid, self._costmap_cb,
            queue_size=1)

    def _costmap_cb(self, message):
        try:
            validate_costmap_metadata(
                message.header.frame_id, self.target_frame,
                message.header.stamp.to_sec(), rospy.Time.now().to_sec(),
                message.info.origin.position.z,
                (message.info.origin.orientation.x,
                 message.info.origin.orientation.y,
                 message.info.origin.orientation.z,
                 message.info.origin.orientation.w),
                self.costmap_max_age, self.future_tolerance,
                self.planarity_tolerance)
            grid = CostmapGrid(
                message.info.width, message.info.height,
                message.info.resolution,
                message.info.origin.position.x,
                message.info.origin.position.y, message.data)
        except (InvalidEvidence, TypeError, ValueError) as error:
            rospy.logwarn_throttle(2.0, "dense sweep ignored costmap: %s", error)
            return
        with self.lock:
            self.costmap = grid
            self.costmap_stamp = message.header.stamp
            self.costmap_received_wall = time.monotonic()

    def _fresh_grid(self):
        with self.lock:
            grid = self.costmap
            stamp = self.costmap_stamp
            received = self.costmap_received_wall
        if grid is None or stamp is None or received is None:
            raise InvalidEvidence("COSTMAP_MISSING")
        if time.monotonic() - received > self.costmap_max_age:
            raise InvalidEvidence("COSTMAP_RECEIPT_STALE")
        validate_snapshot_time(
            stamp.to_sec(), rospy.Time.now().to_sec(), self.costmap_max_age,
            self.future_tolerance, "costmap")
        return grid, stamp

    def _obstacle_cost_evidence(self, grid):
        half_x = self.obstacle_size[0] * 0.5
        half_y = self.obstacle_size[1] * 0.5
        minimum_x = self.obstacle_pose[0] - half_x
        maximum_x = self.obstacle_pose[0] + half_x
        minimum_y = self.obstacle_pose[1] - half_y
        maximum_y = self.obstacle_pose[1] + half_y
        values = []
        for my in range(grid.height):
            y = grid.origin_y + (my + 0.5) * grid.resolution
            if y < minimum_y or y > maximum_y:
                continue
            for mx in range(grid.width):
                x = grid.origin_x + (mx + 0.5) * grid.resolution
                if minimum_x <= x <= maximum_x:
                    values.append(grid.data[my * grid.width + mx])
        return {
            "sample_count": len(values),
            "maximum_cost": max(values) if values else None,
            "lethal_sample_count": sum(
                value >= self.lethal_cost_threshold for value in values),
        }

    def _wait_ready(self):
        deadline = time.monotonic() + self.wait_timeout
        last_models = {}
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                rospy.wait_for_service(self.make_plan_service, timeout=0.2)
                rospy.wait_for_service("/gazebo/get_model_state", timeout=0.2)
                last_models = {
                    name: _model_document(self.get_model_state(name, "world"))
                    for name in self.model_names
                }
                grid, _stamp = self._fresh_grid()
                cost_evidence = self._obstacle_cost_evidence(grid)
                if (all(item["success"] for item in last_models.values()) and
                        cost_evidence["lethal_sample_count"] > 0):
                    return last_models, cost_evidence
            except (rospy.ROSException, InvalidEvidence, TypeError, ValueError):
                pass
            rospy.rostime.wallsleep(0.1)
        raise RuntimeError("DENSE_SWEEP_RUNTIME_NOT_READY: {}".format(
            last_models))

    def _robot_pose(self):
        self.listener.waitForTransform(
            self.target_frame, self.robot_frame, rospy.Time(0),
            rospy.Duration(self.tf_timeout))
        stamp = self.listener.getLatestCommonTime(
            self.target_frame, self.robot_frame)
        translation, quaternion = self.listener.lookupTransform(
            self.target_frame, self.robot_frame, stamp)
        yaw = validate_planar_transform(
            translation, quaternion, stamp.to_sec(),
            rospy.Time.now().to_sec(), self.transform_max_age,
            self.future_tolerance, self.planarity_tolerance)
        return (_finite(translation[0], "robot x"),
                _finite(translation[1], "robot y"), yaw), stamp

    def _pose_message(self, x, y, yaw):
        message = PoseStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.target_frame
        message.pose.position.x = x
        message.pose.position.y = y
        quaternion = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
        message.pose.orientation.x = quaternion[0]
        message.pose.orientation.y = quaternion[1]
        message.pose.orientation.z = quaternion[2]
        message.pose.orientation.w = quaternion[3]
        return message

    def _call_make_plan(self, request):
        result = queue.Queue(maxsize=1)

        def invoke():
            try:
                result.put((True, self.make_plan(request)))
            except Exception as error:  # rospy transports several exception types
                result.put((False, error))

        worker = threading.Thread(target=invoke, name="dense_sweep_make_plan")
        worker.daemon = True
        worker.start()
        try:
            success, value = result.get(timeout=self.plan_call_timeout)
        except queue.Empty:
            raise RuntimeError("MAKE_PLAN_TIMEOUT")
        if not success:
            raise RuntimeError("MAKE_PLAN_FAILED:{}".format(value))
        return value

    def _plan_pose(self, message):
        if message.header.frame_id.lstrip("/") != self.target_frame:
            raise InvalidEvidence("PLAN_POSE_FRAME_MISMATCH")
        orientation = message.pose.orientation
        yaw = validate_planar_quaternion(
            (orientation.x, orientation.y, orientation.z, orientation.w),
            self.planarity_tolerance, "plan pose")
        return (message.pose.position.x, message.pose.position.y, yaw)

    def _path_clear(self, grid, path, candidate):
        for index, (x, y, yaw) in enumerate(interpolate_plan_path(
                path, self.linear_step, self.angular_step)):
            clear, reason = candidate_is_clear(
                grid, self.footprint,
                replace(candidate, x=x, y=y, yaw=yaw),
                self.lethal_cost_threshold)
            if not clear:
                return False, "PATH_" + reason, index + 1, {
                    "x": x, "y": y, "yaw": yaw,
                }
        return True, "CLEAR", index + 1, None

    @staticmethod
    def _path_length(path):
        return sum(math.hypot(right[0] - left[0], right[1] - left[1])
                   for left, right in zip(path[:-1], path[1:]))

    def _evaluate(self, candidate, current_pose):
        manipulation = manipulation_metrics(
            candidate, self.brick_pose, self.arm_offset,
            self.manipulation_reach[0], self.manipulation_reach[1],
            self.manipulation_lateral_limit, self.position_uncertainty)
        observability = observability_metrics(
            candidate, self.brick_pose, self.refine_forward_bounds,
            self.refine_lateral_limit, self.position_uncertainty)
        heading_supported = candidate_bearing_is_supported(
            candidate, current_pose, self.direct_drive_bearing_limit,
            self.heading_gate_entry_bearing)
        grid, grid_stamp = self._fresh_grid()
        footprint_clear, footprint_reason = candidate_is_clear(
            grid, self.footprint, candidate, self.lethal_cost_threshold)
        row = {
            "id": candidate.identifier,
            "pose": {"x": candidate.x, "y": candidate.y,
                     "yaw": candidate.yaw},
            "center_distance": candidate.work_distance,
            "heading_supported": bool(heading_supported),
            "footprint_clear": bool(footprint_clear),
            "footprint_reason": footprint_reason,
            "plan_available": False,
            "plan_reason": "NOT_CHECKED",
            "path_clear": False,
            "path_reason": "NOT_CHECKED",
            "target_clear": False,
            "target_reason": "NOT_CHECKED",
            "manipulation_reachable": bool(manipulation.reachable),
            "manipulation": asdict(manipulation),
            "refine_observable": bool(observability.observable),
            "observability": asdict(observability),
            "costmap_stamp_ns": int(grid_stamp.to_nsec()),
        }
        response = self._call_make_plan(GetPlanRequest(
            start=self._pose_message(*current_pose),
            goal=self._pose_message(candidate.x, candidate.y, candidate.yaw),
            tolerance=self.plan_tolerance))
        if not response.plan.poses:
            row["plan_reason"] = "NO_GLOBAL_PLAN"
            return row
        try:
            validate_optional_path_frame(
                response.plan.header.frame_id, self.target_frame)
            raw_path = tuple(self._plan_pose(pose)
                             for pose in response.plan.poses)
            path = validate_plan_geometry(
                raw_path, current_pose,
                (candidate.x, candidate.y, candidate.yaw),
                self.plan_start_tolerance, self.plan_endpoint_tolerance,
                self.plan_yaw_tolerance)
        except (InvalidEvidence, TypeError, ValueError) as error:
            row["plan_reason"] = "INVALID_PLAN:{}".format(error)
            return row
        row["plan_available"] = True
        row["plan_reason"] = "VALIDATED"
        row["plan_pose_count"] = len(response.plan.poses)
        row["path_length"] = self._path_length(path)
        grid, grid_stamp = self._fresh_grid()
        path_clear, path_reason, checked, collision_pose = self._path_clear(
            grid, path, candidate)
        row.update({
            "path_clear": bool(path_clear),
            "path_reason": path_reason,
            "path_checked_pose_count": checked,
            "path_first_collision_pose": collision_pose,
            "path_costmap_stamp_ns": int(grid_stamp.to_nsec()),
        })
        target_clear, target_reason, target_checked = path_sweep_avoids_target(
            path, self.footprint, self.brick_pose,
            self.brick_length, self.brick_width,
            self.target_safety_padding, self.linear_step, self.angular_step)
        row.update({
            "target_clear": bool(target_clear),
            "target_reason": target_reason,
            "target_checked_pose_count": target_checked,
        })
        return row

    def run(self):
        started = time.monotonic()
        initial_models, obstacle_cost = self._wait_ready()
        current_pose, transform_stamp = self._robot_pose()
        candidates = generate_dense_candidates(
            self.brick_pose, MeasurementKey(1, 0, 0), self.spec)
        rows = []
        for index, candidate in enumerate(candidates):
            if rospy.is_shutdown():
                raise RuntimeError("ROS_SHUTDOWN_DURING_DENSE_SWEEP")
            rows.append(self._evaluate(candidate, current_pose))
            if not (index + 1) % 100:
                rospy.loginfo("dense feasibility sweep %d/%d", index + 1,
                              len(candidates))
        summary = summarize_dense_sweep(rows)
        final_models = {
            name: _model_document(self.get_model_state(name, "world"))
            for name in self.model_names
        }
        payload = {
            "state": "COMPLETE",
            "scenario_id": self.scenario_id,
            "independent_from_m4_candidates": True,
            "target_frame": self.target_frame,
            "robot_pose": {"x": current_pose[0], "y": current_pose[1],
                           "yaw": current_pose[2]},
            "robot_transform_stamp_ns": int(transform_stamp.to_nsec()),
            "brick_pose": list(self.brick_pose),
            "obstacle": {"model": self.obstacle_model,
                         "pose": list(self.obstacle_pose),
                         "size": list(self.obstacle_size),
                         "costmap_evidence": obstacle_cost},
            "padded_footprint": [list(point) for point in self.footprint],
            "lethal_cost_threshold": self.lethal_cost_threshold,
            "sampling": {
                "bearing_step_deg": self.spec.bearing_step_deg,
                "center_distances": list(self.spec.center_distances),
                "yaw_offsets_deg": list(self.spec.yaw_offsets_deg),
            },
            "summary": summary,
            "candidates": rows,
            "initial_models": initial_models,
            "final_models": final_models,
            "wall_duration": time.monotonic() - started,
        }
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        self.output_file.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        rospy.loginfo("[DENSE_FEASIBILITY] %s", json.dumps({
            "state": payload["state"], "scenario_id": self.scenario_id,
            **summary,
        }, sort_keys=True))
        return payload


def main():
    rospy.init_node("dense_feasibility_sweep")
    output = pathlib.Path(rospy.get_param(
        "~output_file", "/tmp/dense-feasibility-failed.json"))
    try:
        DenseFeasibilitySweepNode().run()
    except Exception as error:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps({
            "state": "FAILED", "reason": str(error),
        }, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        rospy.logfatal("dense feasibility sweep failed: %s", error)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
