#!/usr/bin/env python3
"""Read-only Gazebo evaluator; its JSON output has no runtime control edge."""

import json
import math
import os
import pathlib
import tempfile
import threading

import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String


class TrialGroundTruthEvaluator:
    def __init__(self):
        self.output_file = pathlib.Path(rospy.get_param("~output_file"))
        self.brick_model = rospy.get_param("~brick_model", "brick")
        self.minimum_lift = float(rospy.get_param("~minimum_lift", 0.10))
        self.lock = threading.RLock()
        self.phase = "PRE_TRIAL_VALIDATION"
        self.t0_ros_time = None
        self.initial = None
        self.latest = None
        self.maximum_z = None
        self.runtime_terminal = None
        self.evaluator_task_outcome = "PENDING"
        self.model_subscriber = rospy.Subscriber(
            "/gazebo/model_states", ModelStates,
            self._models_cb, queue_size=10)
        self.phase_subscriber = rospy.Subscriber(
            "/baseline/brick_stability/status", String,
            self._phase_cb, queue_size=10)
        self.runtime_subscriber = rospy.Subscriber(
            "/ground_pick/status", String,
            self._runtime_cb, queue_size=20)
        rospy.on_shutdown(self._write)

    @staticmethod
    def _pose(pose):
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        if not all(math.isfinite(float(value)) for value in values):
            return None
        return {
            "position": [float(pose.position.x), float(pose.position.y),
                         float(pose.position.z)],
            "orientation": [float(pose.orientation.x),
                            float(pose.orientation.y),
                            float(pose.orientation.z),
                            float(pose.orientation.w)],
        }

    def _models_cb(self, message):
        try:
            index = message.name.index(self.brick_model)
        except ValueError:
            return
        observed = self._pose(message.pose[index])
        if observed is None:
            return
        with self.lock:
            self.latest = observed
            if self.phase == "PRE_TRIAL_VALIDATION":
                self.initial = observed
            else:
                z = observed["position"][2]
                self.maximum_z = z if self.maximum_z is None else max(
                    self.maximum_z, z)

    def _phase_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if payload.get("state") != "COMPLETE" or \
                payload.get("reason") != "T0_LATCHED":
            return
        with self.lock:
            if self.t0_ros_time is None:
                self.t0_ros_time = float(payload["t0_ros_time"])
                self.phase = "ROBOT_EXECUTION"

    def _runtime_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if payload.get("state") not in ("SUCCEEDED", "FAILED"):
            return
        with self.lock:
            self.runtime_terminal = payload
            self.phase = "EVALUATOR"
            self._write()

    def _payload(self):
        initial_z = (self.initial or {}).get("position", [None] * 3)[2]
        final_z = (self.latest or {}).get("position", [None] * 3)[2]
        lift = None
        if initial_z is not None and final_z is not None:
            lift = float(final_z) - float(initial_z)
        runtime_success = bool(
            (self.runtime_terminal or {}).get("state") == "SUCCEEDED")
        physical_success = bool(
            runtime_success and lift is not None and
            math.isfinite(lift) and lift >= self.minimum_lift)
        if self.runtime_terminal is not None:
            self.evaluator_task_outcome = (
                "RETRIEVAL_SUCCESS" if physical_success else
                "RETRIEVAL_FAILED")
        invalid_reasons = []
        if self.t0_ros_time is None:
            invalid_reasons.append("T0_MISSING")
        if self.initial is None or self.latest is None:
            invalid_reasons.append("BRICK_GT_MISSING")
        return {
            "schema_version": 1,
            "phase": self.phase,
            "t0_ros_time": self.t0_ros_time,
            "runtime_task_state": (self.runtime_terminal or {}).get(
                "runtime_task_state"),
            "evaluator_task_outcome": self.evaluator_task_outcome,
            "initial_brick_pose": self.initial,
            "final_brick_pose": self.latest,
            "maximum_brick_z": self.maximum_z,
            "lift_height": lift,
            "minimum_lift": self.minimum_lift,
            "retrieval_success": physical_success,
            "invalid_trial": bool(invalid_reasons),
            "invalid_reasons": invalid_reasons,
            "control_interfaces": [],
        }

    def _write(self):
        with self.lock:
            payload = self._payload()
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8",
                dir=str(self.output_file.parent), delete=False) as stream:
            json.dump(payload, stream, indent=2, sort_keys=True)
            stream.write("\n")
            temporary = stream.name
        os.replace(temporary, str(self.output_file))


if __name__ == "__main__":
    rospy.init_node("trial_ground_truth_evaluator")
    TrialGroundTruthEvaluator()
    rospy.spin()
