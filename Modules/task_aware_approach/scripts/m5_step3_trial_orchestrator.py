#!/usr/bin/env python3
"""M5 Step 3 three-view adapter around the frozen Step 2/Ground chain."""

import copy
import json
import math
import time

import rospy
from std_msgs.msg import String
import tf2_geometry_msgs
import tf2_ros
import yaml

from m5_step2_trial_orchestrator import (
    M5Step2TrialOrchestrator,
    _key,
)


class M5Step3TrialOrchestrator(M5Step2TrialOrchestrator):
    """Delay the unchanged one-shot Ground handoff until all views are valid."""

    def __init__(self):
        self.viewpoint_sequence_status = None
        self.viewpoint_sequence_history = []
        self.viewpoint_sequence_ready_wall = None
        self.expected_viewpoint_ids = []
        self.multiview_task_center_error = None
        super().__init__()
        document = yaml.safe_load(open(self.viewpoint_file, encoding="utf-8"))
        self.expected_viewpoint_ids = [
            str(item["id"]) for item in document.get("viewpoints", [])
        ]
        if len(self.expected_viewpoint_ids) != 3 or \
                len(set(self.expected_viewpoint_ids)) != 3:
            raise ValueError("M5 Step 3 requires exactly three unique viewpoints")
        if not bool(document.get("hold_after_last_sample")):
            raise ValueError("M5 Step 3 final viewpoint hold is required")
        self.downstream_launch = "m5_step3_ground_downstream.launch"

    def _subscribe(self):
        super()._subscribe()
        self.subscribers.append(rospy.Subscriber(
            "/m1/viewpoint_sequence_status", String,
            self._viewpoint_sequence_cb, queue_size=30))

    def _viewpoint_sequence_cb(self, message):
        try:
            payload = json.loads(message.data)
            generation = int(payload["generation"])
            viewpoint_ids = [str(item) for item in payload["viewpoint_ids"]]
            completed = [str(item) for item in payload["completed_viewpoints"]]
            ready = bool(payload["ready"])
            ros_time = float(payload["ros_time"])
            if generation <= 0 or not math.isfinite(ros_time) or ros_time <= 0.0:
                return
            if len(viewpoint_ids) != len(set(viewpoint_ids)) or \
                    len(completed) != len(set(completed)):
                return
        except (KeyError, TypeError, ValueError):
            return
        record = copy.deepcopy(payload)
        record["received_wall"] = time.monotonic()
        with self.lock:
            self.viewpoint_sequence_status = record
            self.viewpoint_sequence_history.append(record)
            if len(self.viewpoint_sequence_history) > 128:
                del self.viewpoint_sequence_history[0]
            if ready:
                self.viewpoint_sequence_ready_wall = record["received_wall"]

    def _sequence_ready(self):
        with self.lock:
            status = copy.deepcopy(self.viewpoint_sequence_status)
        if status is None or not status.get("ready"):
            return False
        expected = self.expected_viewpoint_ids
        return bool(
            status.get("viewpoint_ids") == expected and
            status.get("completed_viewpoints") == expected and
            status.get("active_viewpoint") == expected[-1] and
            status.get("state") == "SAMPLING:" + expected[-1] and
            int(status.get("generation", 0)) > 0
        )

    def _forwarded_pose_in_world(self):
        pose = self.forwarded_pose
        if pose is None:
            raise RuntimeError("forwarded aerial pose is unavailable")
        if pose.header.frame_id == "world":
            return copy.deepcopy(pose)
        transform = self.tf_buffer.lookup_transform(
            "world", pose.header.frame_id, pose.header.stamp,
            rospy.Duration(1.0))
        return tf2_geometry_msgs.do_transform_pose(pose, transform)

    def _latest_multiview_pair(self, after_wall, after_ros):
        if not self._sequence_ready():
            return None
        with self.lock:
            sequence = copy.deepcopy(self.viewpoint_sequence_status)
            matches = sorted(
                set(self.m5_maps).intersection(self.m5_statuses), reverse=True)
            records = [(
                stamp_ns,
                copy.deepcopy(self.m5_maps[stamp_ns]),
                copy.deepcopy(self.m5_statuses[stamp_ns]),
            ) for stamp_ns in matches]
        expected = self.expected_viewpoint_ids
        world_pose = self._forwarded_pose_in_world()
        expected_center = (
            world_pose.pose.position.x,
            world_pose.pose.position.y,
        )
        for stamp_ns, grid, status in records:
            if grid["received_wall"] <= after_wall or \
                    status["received_wall"] <= after_wall:
                continue
            if stamp_ns <= int(round(after_ros * 1e9)):
                continue
            if status.get("state") != "VALID" or \
                    status.get("multi_view_mode") is not True:
                continue
            if int(status.get("mission_generation", 0)) != \
                    int(sequence["generation"]):
                continue
            if status.get("active_viewpoint") != expected[-1] or \
                    status.get("evidence_viewpoints") != expected:
                continue
            counts = status.get("view_frame_counts", {})
            if any(int(counts.get(identifier, 0)) <= 0
                   for identifier in expected):
                continue
            if int(status.get("free_without_ground_evidence_count", -1)) != 0:
                continue
            center = status.get("task_center")
            if not isinstance(center, list) or len(center) < 2:
                continue
            center_error = math.hypot(
                float(center[0]) - expected_center[0],
                float(center[1]) - expected_center[1])
            if not math.isfinite(center_error) or center_error > 0.25:
                continue
            self.multiview_task_center_error = center_error
            return {
                "stamp_ns": stamp_ns,
                "map": grid,
                "status": status,
                "sequence": sequence,
                "exact_pair": True,
                "expected_viewpoint_ids": list(expected),
                "task_center_error": center_error,
            }
        return None

    def _wait_multiview_ready_pair(self):
        self._wait(self._sequence_ready, self.timeouts["aerial_acquisition"],
                   "m5_step3_viewpoint_sequence")
        with self.lock:
            after_wall = self.viewpoint_sequence_ready_wall
            sequence = copy.deepcopy(self.viewpoint_sequence_status)
        after_ros = float((sequence or {}).get("ros_time", 0.0))
        if after_wall is None or not math.isfinite(after_ros) or after_ros <= 0.0:
            raise RuntimeError("viewpoint sequence ready times are unavailable")
        pair = [None]

        def ready():
            try:
                pair[0] = self._latest_multiview_pair(after_wall, after_ros)
            except (tf2_ros.TransformException, RuntimeError):
                pair[0] = None
            return pair[0] is not None

        self._wait(ready, self.timeouts["aerial_acquisition"],
                   "m5_step3_final_exact_pair")
        self.m5_pair_audit = pair[0]
        self._phase("M5_MULTIVIEW_EVIDENCE_READY")

    def _run_aerial_source(self):
        self._start_downstream()
        self.source_started = time.monotonic()
        self._phase("AERIAL_PERCEPTION")
        self.source_finished = self.source_started
        try:
            self._spawn_traversal_obstacle()
            self._refresh_ground_costmap_after_spawn()
            self._audit_ground_costmap_after_spawn()
        finally:
            self.source_finished = None
        arguments = [
            "scenario_file:=" + self.aerial_scenario_file,
            "viewpoint_file:=" + self.viewpoint_file,
            "p450_initial_x:={}".format(self.scenario.p450_initial[0]),
            "p450_initial_y:={}".format(self.scenario.p450_initial[1]),
            "p450_initial_z:={}".format(self.scenario.p450_initial[2]),
            "p450_initial_yaw:={}".format(self.scenario.p450_initial[3]),
            "sample_duration:=5.0",
        ]
        self._start_child(
            "source", "m5_step3_aerial_source.launch", arguments,
            package="task_aware_approach")
        accepted = [None]

        def accepted_pair():
            accepted[0] = self._accepted_aerial_pose()
            return accepted[0] is not None

        self._wait(accepted_pair, self.timeouts["aerial_acquisition"],
                   "aerial_acquisition")
        self.raw_aerial_pose, matched_bridge_status = accepted[0]
        event = self.source_gate.offer(self._source_measurement(
            self.raw_aerial_pose, "PUBLISHED"))
        if event.state != "FORWARDED":
            raise RuntimeError("aerial source was not forwarded")
        self.forwarded_pose = copy.deepcopy(self.raw_aerial_pose)
        self.forwarded_key = _key(self.forwarded_pose)
        self.forwarded_bridge_status = matched_bridge_status

        self._wait_multiview_ready_pair()
        self.source_finished = time.monotonic()
        self._publish_coarse_once()
        return True

    def _build_result(self):
        result = super()._build_result()
        ready_sequence = (
            copy.deepcopy(self.m5_pair_audit["sequence"])
            if isinstance(self.m5_pair_audit, dict) and
            isinstance(self.m5_pair_audit.get("sequence"), dict)
            else None
        )
        result.update({
            "m5_step3": True,
            "expected_viewpoint_ids": list(self.expected_viewpoint_ids),
            # Preserve the exact READY checkpoint used for handoff.  The live
            # mission status legitimately becomes FAILED:operator_abort when
            # the orchestrator lands P450 after Ground arrival.
            "viewpoint_sequence_status": ready_sequence,
            "viewpoint_sequence_terminal_status": (
                self.viewpoint_sequence_status
            ),
            "viewpoint_sequence_history": self.viewpoint_sequence_history,
            "multiview_task_center_error": self.multiview_task_center_error,
        })
        return result


if __name__ == "__main__":
    rospy.init_node("m5_step3_trial_orchestrator")
    M5Step3TrialOrchestrator().run()
