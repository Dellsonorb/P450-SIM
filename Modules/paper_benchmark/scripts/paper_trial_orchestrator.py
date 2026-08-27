#!/usr/bin/env python3
"""Method-only composition around the frozen physical baseline runtime."""

import copy
import pathlib
import subprocess
import sys
import time

import rospy
from std_msgs.msg import String


baseline_package = pathlib.Path(subprocess.check_output(
    ["rospack", "find", "system_baseline_freeze"], text=True).strip())
baseline_scripts = str(baseline_package / "scripts")
if baseline_scripts not in sys.path:
    sys.path.insert(0, baseline_scripts)

task_package = pathlib.Path(subprocess.check_output(
    ["rospack", "find", "task_aware_approach"], text=True).strip())
task_scripts = str(task_package / "scripts")
if task_scripts not in sys.path:
    sys.path.insert(0, task_scripts)

from baseline_trial_orchestrator import (  # noqa: E402
    BaselineTrialOrchestrator,
    _key,
)
from m5_step3_trial_orchestrator import M5Step3TrialOrchestrator  # noqa: E402
from m5_step2_trial_orchestrator import M3TrialOrchestrator  # noqa: E402


METHOD_STRATEGIES = {
    "ground_only": "ground",
    "pose_only_uav": "aerial",
    "aerial_bev": "aerial",
    "rbp": "aerial",
}


class PaperTrialOrchestrator(BaselineTrialOrchestrator):
    """Select input/evidence policy without changing any frozen algorithm."""

    def __init__(self):
        self.benchmark_method = rospy.get_param("~benchmark_method")
        self.aerial_bev_evidence = None
        self.pose_only_ready_sequence = None
        if self.benchmark_method not in METHOD_STRATEGIES:
            raise ValueError("unsupported paper benchmark method")
        expected_strategy = METHOD_STRATEGIES[self.benchmark_method]
        requested_strategy = rospy.get_param("~strategy")
        requested_downstream = rospy.get_param("~downstream_mode", "pose_only")
        if requested_strategy != expected_strategy or \
                requested_downstream != "pose_only":
            raise ValueError("paper benchmark method/strategy mismatch")
        # The frozen physical orchestrator inherits through M5 Step 2, whose
        # constructor intentionally accepts only aerial/task_aware.  Bootstrap
        # that constructor contract, then restore the paper method before any
        # child process or measurement is started.  This changes no runtime
        # algorithm: source gate, process wiring and audit all use the restored
        # requested method.
        bootstrap_strategy = "aerial"
        bootstrap_downstream = "task_aware"
        rospy.set_param("~strategy", bootstrap_strategy)
        rospy.set_param("~downstream_mode", bootstrap_downstream)
        try:
            super().__init__()
        finally:
            rospy.set_param("~strategy", requested_strategy)
            rospy.set_param("~downstream_mode", requested_downstream)
        self.strategy = requested_strategy
        self.downstream_mode = requested_downstream
        self.source_gate = type(self.source_gate)(self.strategy)
        self.downstream_package = "paper_benchmark"
        if self.benchmark_method == "aerial_bev":
            self.downstream_launch = "aerial_bev_ground_downstream.launch"
        elif self.benchmark_method == "rbp":
            self.downstream_package = "irm_base_placement"
            self.downstream_launch = "rbp_ground_downstream.launch"
        else:
            self.downstream_launch = "pose_only_ground_downstream.launch"
        self.method_runtime_audit = {
            "method": self.benchmark_method,
            "strategy": self.strategy,
            "candidate_policy": (
                "pose_only_single_candidate" if
                self.benchmark_method in ("pose_only_uav", "aerial_bev") else
                "sampled_reachability_ik" if self.benchmark_method == "rbp" else
                "ground_initial_discovery"),
            "m4_candidate_generation_enabled": False,
            "m5_mapper_required": self.benchmark_method == "aerial_bev",
            "reachability_map_required": self.benchmark_method == "rbp",
        }

    def _subscribe(self):
        super()._subscribe()
        self.subscribers.append(rospy.Subscriber(
            "/paper/aerial_bev_evidence", String,
            self._aerial_bev_evidence_cb, queue_size=20))

    def _aerial_bev_evidence_cb(self, message):
        try:
            payload = __import__("json").loads(message.data)
            if not isinstance(payload, dict):
                return
        except (TypeError, ValueError):
            return
        with self.lock:
            self.aerial_bev_evidence = copy.deepcopy(payload)

    def _start_child(self, name, launch_file, arguments=None, package=None):
        if name == "source" and launch_file == "ground_discovery_phase.launch":
            launch_file = "ground_discovery_side_up.launch"
            package = "paper_benchmark"
        elif (name == "source" and
              self.benchmark_method in ("pose_only_uav", "rbp") and
              launch_file == "m5_step3_aerial_source.launch"):
            launch_file = "multiview_pose_source.launch"
            package = "paper_benchmark"
        return super()._start_child(name, launch_file, arguments, package)

    def _start_downstream(self):
        super()._start_downstream()
        if self.benchmark_method == "rbp":
            self._wait(
                lambda: (self.approach_status or {}).get("state") == "READY",
                self.timeouts["downstream_ready"], "rbp_approach_ready")

    def _mark_information_t0(self):
        """Expose the inherited one-way scientific boundary in this adapter."""
        return super()._mark_information_t0()

    def _run_ground_source(self):
        self._phase("WAITING_BRICK_STABILITY")
        self._wait(
            self._stability_ready, self.timeouts["ground_discovery"],
            "brick_stability_preflight")
        self._phase("BRICK_STABILITY_READY")
        self.brick_stability_at_release = self._require_stability_ready()
        self._prepare_static_environment()
        self._mark_information_t0()
        return super()._run_ground_source()

    def _run_pose_only_aerial_source(self):
        self._start_downstream()
        self.source_started = time.monotonic()
        self._phase("AERIAL_PERCEPTION")
        arguments = [
            "scenario_file:=" + self.aerial_scenario_file,
            "viewpoint_file:=" + self.viewpoint_file,
            "p450_initial_x:={}".format(self.scenario.p450_initial[0]),
            "p450_initial_y:={}".format(self.scenario.p450_initial[1]),
            "p450_initial_z:={}".format(self.scenario.p450_initial[2]),
            "p450_initial_yaw:={}".format(self.scenario.p450_initial[3]),
            "sample_duration:=5.0",
            "brick_length:=0.240",
            "brick_width:=0.115",
            "brick_height:=0.053",
            "brick_orientation_mode:=side_up",
        ]
        # _start_child maps this frozen M5 launch name to the M1-only paper
        # wrapper.  Keeping the call-site name preserves the existing source
        # lifecycle while making the absence of the M5 mapper explicit.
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
        self._wait(self._sequence_ready,
                   self.timeouts["aerial_acquisition"],
                   "pose_only_viewpoint_sequence")
        with self.lock:
            self.pose_only_ready_sequence = copy.deepcopy(
                self.viewpoint_sequence_status)
        self.source_finished = time.monotonic()
        self._phase("POSE_ONLY_MULTIVIEW_COMPLETE")
        self._abort_and_land_p450()
        self._stop_child("source")
        self._remove_occlusion_obstacles()
        self._spawn_traversal_obstacle()
        self._wait_occlusion_costmap_clear()
        self._wait_traversal_costmap()
        self._publish_coarse_once()
        return True

    def _run_aerial_source(self):
        self._phase("WAITING_BRICK_STABILITY")
        self._wait(
            self._stability_ready, self.timeouts["aerial_acquisition"],
            "brick_stability_preflight")
        self._phase("BRICK_STABILITY_READY")
        self.brick_stability_at_release = self._require_stability_ready()
        self._prepare_static_environment()
        if self.benchmark_method in ("pose_only_uav", "rbp"):
            return self._run_pose_only_aerial_source()
        return super()._run_aerial_source()

    def _publish_coarse_once(self):
        if self.benchmark_method != "ground_only":
            return super()._publish_coarse_once()
        # Bypass only the aerial RGB frontend audit.  One-shot publication,
        # subscriber readiness, and every frozen downstream contract remain
        # the inherited M3 implementation.
        M5Step3TrialOrchestrator._publish_coarse_once(self)

    def _run_downstream(self):
        if self.benchmark_method == "aerial_bev":
            # M5 evidence remains live until the gated decision is made, then
            # the inherited quiescence barrier lands P450 before manipulation.
            return super()._run_downstream()
        # Ground-only and Pose-only have no M5 source and therefore no M5
        # quiescence event.  Reuse the frozen common Ground terminal wait.
        return M3TrialOrchestrator._run_downstream(self)

    def _build_result(self):
        result = super()._build_result()
        result["benchmark_method"] = self.benchmark_method
        result["method_runtime_audit"] = copy.deepcopy(
            self.method_runtime_audit)
        if self.benchmark_method in ("pose_only_uav", "rbp"):
            result["viewpoint_sequence_status"] = copy.deepcopy(
                self.pose_only_ready_sequence)
            result["expected_viewpoint_ids"] = list(
                self.expected_viewpoint_ids)
        elif self.benchmark_method == "aerial_bev":
            result["aerial_bev_evidence"] = copy.deepcopy(
                self.aerial_bev_evidence)
        return result


if __name__ == "__main__":
    rospy.init_node("paper_trial_orchestrator")
    PaperTrialOrchestrator().run()
