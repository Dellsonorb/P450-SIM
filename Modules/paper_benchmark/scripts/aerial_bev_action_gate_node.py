#!/usr/bin/env python3
"""Fail-closed M5 gate in front of one frozen Pose-only move_base goal."""

import copy
from dataclasses import asdict
import json
import math
import queue
import threading
import time

import actionlib
import rospy
import tf
from geometry_msgs.msg import PoseStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal, MoveBaseResult
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan, GetPlanRequest
from std_msgs.msg import String

from paper_benchmark.aerial_bev_gate import (
    AerialGateError, bind_status_to_source_key, decide_aerial_gate,
)
from task_aware_approach.aerial_evidence import (
    AerialEvidenceEvaluator, AerialGridMessage, AerialSnapshotError,
    ExactAerialPairCache, PlanarTransform, validate_snapshot,
)
from task_aware_approach.feasibility import (
    InvalidEvidence, validate_optional_path_frame, validate_plan_geometry,
    validate_planar_quaternion,
)


def _finite(value, name):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(name + " is not finite")
    return value


def _yaw(orientation, tolerance=0.05):
    quaternion = tuple(_finite(value, "quaternion") for value in (
        orientation.x, orientation.y, orientation.z, orientation.w))
    return validate_planar_quaternion(quaternion, tolerance, "plan pose")


class AerialBevActionGateNode:
    """Validate one frozen candidate against exact-paired M5 evidence."""

    def __init__(self):
        self.lock = threading.RLock()
        self.target_frame = rospy.get_param("~target_frame", "odom").lstrip("/")
        self.robot_frame = rospy.get_param("~robot_frame", "base_link").lstrip("/")
        self.aerial_frame = rospy.get_param("~aerial_frame", "world").lstrip("/")
        self.action_name = rospy.get_param(
            "~action_name", "/paper/aerial_bev_move_base")
        self.downstream_action = rospy.get_param(
            "~downstream_action", "/move_base")
        self.make_plan_service = rospy.get_param(
            "~make_plan_service", "/move_base/make_plan")
        self.map_max_age = float(rospy.get_param("~aerial_map_max_age", 0.50))
        self.pair_timeout = float(rospy.get_param("~aerial_pair_timeout", 5.0))
        self.future_tolerance = float(rospy.get_param("~future_tolerance", 0.05))
        self.tf_timeout = float(rospy.get_param("~tf_timeout", 2.0))
        self.task_center_tolerance = float(rospy.get_param(
            "~aerial_task_center_tolerance", 0.25))
        self.map_center_tolerance = float(rospy.get_param(
            "~aerial_map_center_tolerance", 1e-6))
        self.origin_planarity_tolerance = float(rospy.get_param(
            "~aerial_origin_planarity_tolerance", 1e-6))
        self.planarity_tolerance = float(rospy.get_param(
            "~planarity_tolerance", 0.05))
        self.plan_call_timeout = float(rospy.get_param(
            "~plan_call_timeout", 3.0))
        self.plan_tolerance = float(rospy.get_param("~plan_tolerance", 0.05))
        self.plan_start_tolerance = float(rospy.get_param(
            "~plan_start_position_tolerance", 0.15))
        self.plan_endpoint_tolerance = float(rospy.get_param(
            "~plan_endpoint_position_tolerance", 0.05))
        self.plan_endpoint_yaw_tolerance = float(rospy.get_param(
            "~plan_endpoint_yaw_tolerance", 0.35))
        self.linear_step = float(rospy.get_param(
            "~target_sweep_linear_step", 0.025))
        self.angular_step = float(rospy.get_param(
            "~target_sweep_angular_step", 0.025))
        self.brick_size = (
            float(rospy.get_param("~brick_length", 0.240)),
            float(rospy.get_param("~brick_width", 0.053)),
        )
        footprint = rospy.get_param(
            "~padded_footprint",
            [[-0.52, -0.39], [-0.52, 0.39],
             [0.52, 0.39], [0.52, -0.39]])
        self.footprint = tuple((float(point[0]), float(point[1]))
                               for point in footprint)
        self.evaluator = AerialEvidenceEvaluator(
            free_reward=float(rospy.get_param("~aerial_free_reward", 0.05)),
            unknown_penalty=float(rospy.get_param(
                "~aerial_unknown_penalty", 0.10)))
        self.pairs = ExactAerialPairCache(int(rospy.get_param(
            "~aerial_cache_capacity", 64)))
        self.coarse = None
        self.source_key = None
        self.last_input_error = None

        self.listener = tf.TransformListener()
        self.make_plan = rospy.ServiceProxy(self.make_plan_service, GetPlan)
        self.downstream = actionlib.SimpleActionClient(
            self.downstream_action, MoveBaseAction)
        self.audit = rospy.Publisher(
            "/paper/aerial_bev_evidence", String, queue_size=10, latch=True)
        self.internal_status = rospy.Publisher(
            "/m5/internal_approach_status", String, queue_size=20)
        self.zero_velocity = rospy.Publisher("/cmd_vel", Twist, queue_size=2)
        rospy.Subscriber("/m5/aerial_traversability", OccupancyGrid,
                         self._map_cb, queue_size=4)
        rospy.Subscriber("/m5/status", String, self._status_cb, queue_size=20)
        rospy.Subscriber("/m3/coarse_pose", PoseStamped,
                         self._coarse_cb, queue_size=2)
        rospy.Subscriber("/paper/pose_only_approach_status", String,
                         self._approach_status_cb, queue_size=20)
        self.server = actionlib.SimpleActionServer(
            self.action_name, MoveBaseAction,
            execute_cb=self._execute, auto_start=False)
        self.server.start()
        self._publish_audit("READY", "AWAITING_SINGLE_CANDIDATE")

    def _publish_audit(self, state, reason, **details):
        payload = {
            "state": state, "reason": reason,
            "status_ros_time": rospy.Time.now().to_sec(),
            "status_wall_time": time.time(),
            "candidate_count": 1,
            "ranking_enabled": False,
        }
        payload.update(details)
        self.audit.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[PAPER_AERIAL_BEV] %s", json.dumps(payload, sort_keys=True))

    def _map_cb(self, message):
        received = rospy.Time.now().to_nsec()
        orientation = message.info.origin.orientation
        try:
            grid = AerialGridMessage(
                stamp_ns=message.header.stamp.to_nsec(),
                frame_id=message.header.frame_id,
                width=message.info.width, height=message.info.height,
                resolution=message.info.resolution,
                origin_x=message.info.origin.position.x,
                origin_y=message.info.origin.position.y,
                origin_z=message.info.origin.position.z,
                origin_quaternion=(orientation.x, orientation.y,
                                   orientation.z, orientation.w),
                data=tuple(message.data))
            if grid.stamp_ns <= 0:
                raise ValueError("zero map stamp")
            with self.lock:
                self.pairs.put_map(grid.stamp_ns, grid, received)
                self.last_input_error = None
        except (TypeError, ValueError) as error:
            with self.lock:
                self.last_input_error = "AERIAL_MAP_INVALID: " + str(error)

    def _status_cb(self, message):
        received = rospy.Time.now().to_nsec()
        try:
            payload = json.loads(message.data)
            stamp = _finite(payload["source_stamp"], "source_stamp")
            stamp_ns = int(round(stamp * 1_000_000_000))
            if stamp_ns <= 0:
                raise ValueError("source_stamp is not positive")
            with self.lock:
                self.pairs.put_status(stamp_ns, copy.deepcopy(payload), received)
                self.last_input_error = None
        except (KeyError, TypeError, ValueError) as error:
            with self.lock:
                self.last_input_error = "AERIAL_STATUS_INVALID: " + str(error)

    def _coarse_cb(self, message):
        try:
            if message.header.frame_id.lstrip("/") != self.target_frame:
                raise ValueError("coarse frame mismatch")
            if message.header.stamp.to_nsec() <= 0:
                raise ValueError("coarse stamp is zero")
            _finite(message.pose.position.x, "coarse x")
            _finite(message.pose.position.y, "coarse y")
            _yaw(message.pose.orientation, self.planarity_tolerance)
            key = (int(message.header.stamp.secs),
                   int(message.header.stamp.nsecs), int(message.header.seq))
            with self.lock:
                if self.coarse is None:
                    self.coarse = copy.deepcopy(message)
                    self.source_key = key
        except (TypeError, ValueError, InvalidEvidence) as error:
            self._publish_audit("REJECTED", "COARSE_POSE_INVALID",
                                detail=str(error))

    def _approach_status_cb(self, message):
        try:
            payload = json.loads(message.data)
            with self.lock:
                key = self.source_key
            payload = bind_status_to_source_key(payload, key)
        except (TypeError, ValueError, AerialGateError) as error:
            self._publish_audit("REJECTED", "STATUS_SOURCE_KEY_INVALID",
                                detail=str(error))
            return
        self.internal_status.publish(String(data=json.dumps(
            payload, sort_keys=True)))

    def _transform(self, target, source, stamp):
        try:
            self.listener.waitForTransform(
                target, source, stamp, rospy.Duration(self.tf_timeout))
            translation, quaternion = self.listener.lookupTransform(
                target, source, stamp)
            values = tuple(_finite(value, "TF translation")
                           for value in translation)
            if abs(values[2]) > self.planarity_tolerance:
                raise AerialSnapshotError("AERIAL_TF_INVALID")
            yaw = validate_planar_quaternion(
                quaternion, self.planarity_tolerance, "aerial TF")
            return PlanarTransform(values[0], values[1], yaw)
        except AerialSnapshotError:
            raise
        except (tf.Exception, InvalidEvidence, TypeError, ValueError) as error:
            raise AerialSnapshotError("AERIAL_TF_MISSING", str(error))

    @staticmethod
    def _apply(transform, x, y):
        cosine, sine = math.cos(transform.yaw), math.sin(transform.yaw)
        return (transform.x + cosine * x - sine * y,
                transform.y + sine * x + cosine * y)

    def _expected_task_center(self, coarse):
        transform = self._transform(
            self.aerial_frame, self.target_frame, coarse.header.stamp)
        return self._apply(transform, coarse.pose.position.x,
                           coarse.pose.position.y)

    def _fresh_snapshot(self, expected_center):
        with self.lock:
            pair = self.pairs.newest_pair()
            input_error = self.last_input_error
        if pair is None:
            raise AerialSnapshotError(
                "AERIAL_MAP_MISSING", input_error or "no exact pair")
        _key, grid, map_received, status, status_received = pair
        return validate_snapshot(
            grid, status, now_ns=rospy.Time.now().to_nsec(),
            map_received_ns=map_received, status_received_ns=status_received,
            expected_frame=self.aerial_frame,
            max_age_ns=int(round(self.map_max_age * 1_000_000_000)),
            future_tolerance_ns=int(round(
                self.future_tolerance * 1_000_000_000)),
            expected_task_center_xy=expected_center,
            task_center_tolerance=self.task_center_tolerance,
            map_center_tolerance=self.map_center_tolerance,
            planarity_tolerance=self.origin_planarity_tolerance)

    def _wait_snapshot(self, expected_center):
        deadline = time.monotonic() + self.pair_timeout
        last = AerialSnapshotError("AERIAL_MAP_MISSING")
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                return self._fresh_snapshot(expected_center)
            except AerialSnapshotError as error:
                last = error
            rospy.rostime.wallsleep(0.02)
        raise last

    def _robot_pose(self):
        self.listener.waitForTransform(
            self.target_frame, self.robot_frame, rospy.Time(0),
            rospy.Duration(self.tf_timeout))
        translation, quaternion = self.listener.lookupTransform(
            self.target_frame, self.robot_frame, rospy.Time(0))
        return (_finite(translation[0], "robot x"),
                _finite(translation[1], "robot y"),
                validate_planar_quaternion(
                    quaternion, self.planarity_tolerance, "robot pose"))

    def _pose(self, values):
        message = PoseStamped()
        message.header.frame_id = self.target_frame
        message.header.stamp = rospy.Time.now()
        message.pose.position.x, message.pose.position.y = values[:2]
        quaternion = tf.transformations.quaternion_from_euler(
            0.0, 0.0, values[2])
        (message.pose.orientation.x, message.pose.orientation.y,
         message.pose.orientation.z, message.pose.orientation.w) = quaternion
        return message

    def _call_make_plan(self, request):
        result = queue.Queue(maxsize=1)

        def invoke():
            try:
                result.put((True, self.make_plan(request)))
            except Exception as error:  # rospy service transport errors
                result.put((False, error))

        worker = threading.Thread(target=invoke, name="paper_bev_make_plan")
        worker.daemon = True
        worker.start()
        try:
            success, value = result.get(timeout=self.plan_call_timeout)
        except queue.Empty as exc:
            raise RuntimeError("MAKE_PLAN_TIMEOUT") from exc
        if not success:
            raise RuntimeError("MAKE_PLAN_FAILED: " + str(value))
        return value

    def _path(self, goal):
        if goal.header.frame_id.lstrip("/") != self.target_frame:
            raise InvalidEvidence("GOAL_FRAME_MISMATCH")
        current = self._robot_pose()
        goal_values = (goal.pose.position.x, goal.pose.position.y,
                       _yaw(goal.pose.orientation, self.planarity_tolerance))
        response = self._call_make_plan(GetPlanRequest(
            start=self._pose(current), goal=goal,
            tolerance=self.plan_tolerance))
        validate_optional_path_frame(
            response.plan.header.frame_id, self.target_frame)
        raw = []
        for pose in response.plan.poses:
            if pose.header.frame_id.lstrip("/") != self.target_frame:
                raise InvalidEvidence("PLAN_POSE_FRAME_MISMATCH")
            raw.append((pose.pose.position.x, pose.pose.position.y,
                        _yaw(pose.pose.orientation,
                             self.planarity_tolerance)))
        return validate_plan_geometry(
            raw, current, goal_values, self.plan_start_tolerance,
            self.plan_endpoint_tolerance, self.plan_endpoint_yaw_tolerance)

    def _evaluate(self, target_pose):
        with self.lock:
            coarse = copy.deepcopy(self.coarse)
            key = self.source_key
        if coarse is None or key is None:
            raise AerialSnapshotError("COARSE_POSE_MISSING")
        expected_center = self._expected_task_center(coarse)
        path = self._path(target_pose)
        # Reacquire after the potentially slow planner RPC.  This is the
        # final fail-closed freshness/task-center check before forwarding.
        snapshot = self._wait_snapshot(expected_center)
        transform = self._transform(
            self.aerial_frame, self.target_frame,
            rospy.Time(secs=snapshot.stamp_ns // 1_000_000_000,
                       nsecs=snapshot.stamp_ns % 1_000_000_000))
        brick_yaw = _yaw(coarse.pose.orientation, self.planarity_tolerance)
        evidence = self.evaluator.evaluate(
            snapshot=snapshot, path=path,
            padded_footprint=self.footprint,
            planar_transform=transform,
            linear_step=self.linear_step, angular_step=self.angular_step,
            task_center_error=snapshot.task_center_error,
            transform_stamp_ns=snapshot.stamp_ns,
            target_pose=(coarse.pose.position.x, coarse.pose.position.y,
                         brick_yaw),
            target_size=self.brick_size,
            self_footprint=self.footprint)
        return decide_aerial_gate(asdict(evidence)), key, path

    def _abort(self, reason, detail=""):
        self.zero_velocity.publish(Twist())
        self._publish_audit("REJECTED", reason, detail=detail,
                            goal_forwarded=False)
        self.server.set_aborted(MoveBaseResult(), reason)

    def _execute(self, goal):
        try:
            decision, key, path = self._evaluate(goal.target_pose)
            evidence = dict(decision.evidence)
            audit = {
                "source_key": list(key),
                "goal": {
                    "frame_id": goal.target_pose.header.frame_id,
                    "x": goal.target_pose.pose.position.x,
                    "y": goal.target_pose.pose.position.y,
                    "yaw": _yaw(goal.target_pose.pose.orientation,
                                self.planarity_tolerance),
                },
                "validated_path_pose_count": len(path),
                "goal_forwarded": decision.forward_goal,
                "evidence": evidence,
            }
            if not decision.forward_goal:
                self._abort(decision.reason)
                self._publish_audit("REJECTED", decision.reason, **audit)
                return
            self._publish_audit("FORWARDING", decision.reason, **audit)
            if not self.downstream.wait_for_server(rospy.Duration(5.0)):
                self._abort("MOVE_BASE_UNAVAILABLE")
                return
            self.downstream.send_goal(
                MoveBaseGoal(target_pose=copy.deepcopy(goal.target_pose)),
                feedback_cb=lambda feedback: self.server.publish_feedback(
                    feedback))
            while not rospy.is_shutdown():
                if self.server.is_preempt_requested():
                    self.downstream.cancel_goal()
                    self.zero_velocity.publish(Twist())
                    self._publish_audit("PREEMPTED", "GOAL_PREEMPTED",
                                        goal_forwarded=True)
                    self.server.set_preempted(MoveBaseResult())
                    return
                if self.downstream.wait_for_result(rospy.Duration(0.05)):
                    break
            state = self.downstream.get_state()
            result = self.downstream.get_result() or MoveBaseResult()
            if state == 3:
                self._publish_audit("ARRIVED", "DOWNSTREAM_SUCCEEDED", **audit)
                self.server.set_succeeded(result)
            else:
                self.zero_velocity.publish(Twist())
                self._publish_audit(
                    "NAVIGATION_FAILED", "DOWNSTREAM_ACTION_STATE_{}".format(state),
                    **audit)
                self.server.set_aborted(result, "downstream move_base failed")
        except (AerialGateError, AerialSnapshotError, InvalidEvidence,
                RuntimeError, TypeError, ValueError, tf.Exception) as error:
            reason = getattr(error, "reason", "AERIAL_EVIDENCE_INVALID")
            self._abort(str(reason), str(error))


if __name__ == "__main__":
    rospy.init_node("paper_aerial_bev_gate")
    AerialBevActionGateNode()
    rospy.spin()
