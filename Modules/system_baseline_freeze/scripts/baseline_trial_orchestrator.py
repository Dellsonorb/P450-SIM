#!/usr/bin/env python3
"""Baseline adapter: frozen M5 Step 3 orchestration, physical Ground wrapper."""
import copy
import json
import math
import pathlib
import subprocess
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

task_package = pathlib.Path(subprocess.check_output(
    ["rospack", "find", "task_aware_approach"], text=True).strip())
task_scripts = str(task_package / "scripts")
if task_scripts not in sys.path:
    sys.path.insert(0, task_scripts)

from m5_step3_trial_orchestrator import M5Step3TrialOrchestrator, _key  # noqa: E402


class BaselineTrialOrchestrator(M5Step3TrialOrchestrator):
    def __init__(self):
        self.baseline_quality_by_key = {}
        self.aerial_quality_history = []
        self.brick_contract_audit = None
        self.accepted_frontend_audit = None
        self.brick_stability_status = None
        self.brick_stability_history = []
        self.brick_stability_at_release = None
        self.stability_enforced = False
        self.aerial_grid_audit_by_stamp = {}
        self.startup_stow_status = None
        self.startup_stow_history = []
        self.simulation_start_status = None
        self.simulation_start_history = []
        self.handoff_audit_history = []
        self.pick_log_compat_audit = None
        self.navigation_scan_by_kind = {"raw": {}, "filtered": {}}
        self.navigation_scan_filter_audit = []
        self.navigation_trace = []
        self.navigation_trace_maximum = 2048
        self.navigation_trace_last_stamp_ns = 0
        self.navigation_raw_command = [0.0, 0.0]
        self.navigation_gated_command = [0.0, 0.0]
        self.heading_gate_state = ""
        self.startup_stow_timeout = float(rospy.get_param(
            "~startup_stow_timeout", 80.0))
        self.information_phase = "PRE_TRIAL_VALIDATION"
        self.information_t0 = None
        self.static_environment_prepared = False
        self.static_environment_audit = None
        self.persistent_occlusion_ready = False
        super().__init__()
        self.downstream_package = "system_baseline_freeze"
        self.downstream_launch = "baseline_m5_downstream.launch"

    def _subscribe(self):
        super()._subscribe()
        self.subscribers.append(rospy.Subscriber(
            "/ground_pick/aerial_perception_quality", String,
            self._baseline_quality_cb, queue_size=30))
        # The Bridge output remains the keyed downstream authority.  Observe
        # the M1 payload directly as well so baseline provenance cannot lose
        # physical-contract fields if a compatibility bridge later narrows
        # its forwarded status schema.
        self.subscribers.append(rospy.Subscriber(
            "/m1_aerial_brick_pose/quality_status", String,
            self._m1_quality_cb, queue_size=30))
        self.subscribers.append(rospy.Subscriber(
            "/baseline/brick_stability/status", String,
            self._brick_stability_cb, queue_size=50))
        self.subscribers.append(rospy.Subscriber(
            "/baseline/startup_stow/status", String,
            self._startup_stow_cb, queue_size=20))
        self.subscribers.append(rospy.Subscriber(
            "/baseline/simulation_start/status", String,
            self._simulation_start_cb, queue_size=20))
        self.subscribers.append(rospy.Subscriber(
            "/baseline/handoff/audit", String,
            self._handoff_audit_cb, queue_size=20))
        self.subscribers.append(rospy.Subscriber(
            "/baseline/pick_log_adapter/audit", String,
            self._pick_log_compat_audit_cb, queue_size=10))
        self.subscribers.append(rospy.Subscriber(
            "/m5/aerial_traversability", OccupancyGrid,
            self._aerial_grid_cb, queue_size=10))
        self.subscribers.append(rospy.Subscriber(
            "/scan", LaserScan, self._navigation_raw_scan_cb, queue_size=10))
        self.subscribers.append(rospy.Subscriber(
            "/navigation/scan_self_filtered", LaserScan,
            self._navigation_filtered_scan_cb, queue_size=10))
        self.subscribers.append(rospy.Subscriber(
            "/navigation/raw_cmd_vel", Twist,
            self._navigation_raw_command_cb, queue_size=10))
        self.subscribers.append(rospy.Subscriber(
            "/heading_gate/state", String,
            self._heading_gate_state_cb, queue_size=10))

    @staticmethod
    def _planar_command(message):
        return [float(message.linear.x), float(message.angular.z)]

    def _navigation_raw_command_cb(self, message):
        command = self._planar_command(message)
        if not all(math.isfinite(value) for value in command):
            return
        with self.lock:
            self.navigation_raw_command = command

    def _heading_gate_state_cb(self, message):
        with self.lock:
            self.heading_gate_state = str(message.data)

    def _cmd_cb(self, message):
        super()._cmd_cb(message)
        command = self._planar_command(message)
        if not all(math.isfinite(value) for value in command):
            return
        with self.lock:
            self.navigation_gated_command = command

    def _odom_cb(self, message):
        super()._odom_cb(message)
        stamp_ns = int(message.header.stamp.to_nsec())
        if stamp_ns <= 0:
            return
        twist = message.twist.twist
        with self.lock:
            odom_pose = list(self.latest_odom)
        sample = {
            "stamp_ns": stamp_ns,
            "pose": [float(value) for value in odom_pose],
            "measured_odom_twist": [float(twist.linear.x),
                                    float(twist.linear.y),
                                    float(twist.angular.z)],
        }
        if not all(math.isfinite(value) for value in
                   sample["pose"] + sample["measured_odom_twist"]):
            return
        with self.lock:
            # Five samples per simulated second are sufficient to reconstruct
            # DWA/gate/plant tracking while keeping the provenance bounded.
            if stamp_ns - self.navigation_trace_last_stamp_ns < 200000000:
                return
            self.navigation_trace_last_stamp_ns = stamp_ns
            sample["raw_command"] = list(self.navigation_raw_command)
            sample["gated_command"] = list(self.navigation_gated_command)
            sample["heading_gate_state"] = self.heading_gate_state
            self.navigation_trace.append(sample)
            if len(self.navigation_trace) > self.navigation_trace_maximum:
                del self.navigation_trace[0]

    @staticmethod
    def _scan_audit(message):
        finite = 0
        nan = 0
        infinite = 0
        for value in message.ranges:
            if math.isnan(value):
                nan += 1
            elif math.isinf(value):
                infinite += 1
            elif message.range_min <= value <= message.range_max:
                finite += 1
        return {
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "frame_id": message.header.frame_id.lstrip("/"),
            "sample_count": len(message.ranges),
            "finite_point_count": finite,
            "nan_count": nan,
            "infinite_count": infinite,
        }

    def _navigation_raw_scan_cb(self, message):
        self._navigation_scan_cb("raw", message)

    def _navigation_filtered_scan_cb(self, message):
        self._navigation_scan_cb("filtered", message)

    def _navigation_scan_cb(self, kind, message):
        audit = self._scan_audit(message)
        stamp_ns = audit["stamp_ns"]
        if stamp_ns <= 0 or audit["frame_id"] != "navigation_laser_link":
            return
        other = "filtered" if kind == "raw" else "raw"
        with self.lock:
            self.navigation_scan_by_kind[kind][stamp_ns] = audit
            counterpart = self.navigation_scan_by_kind[other].get(stamp_ns)
            if counterpart is not None:
                raw = audit if kind == "raw" else counterpart
                filtered = audit if kind == "filtered" else counterpart
                pair = {
                    "stamp_ns": stamp_ns,
                    "frame_id": raw["frame_id"],
                    "sample_count": raw["sample_count"],
                    "raw_finite_point_count": raw["finite_point_count"],
                    "filtered_finite_point_count": filtered[
                        "finite_point_count"],
                    "removed_self_point_count": max(
                        0, raw["finite_point_count"] -
                        filtered["finite_point_count"]),
                    "filtered_nan_count": filtered["nan_count"],
                }
                self.navigation_scan_filter_audit.append(pair)
                if len(self.navigation_scan_filter_audit) > 512:
                    del self.navigation_scan_filter_audit[0]
                del self.navigation_scan_by_kind["raw"][stamp_ns]
                del self.navigation_scan_by_kind["filtered"][stamp_ns]
            for cache in self.navigation_scan_by_kind.values():
                while len(cache) > 128:
                    del cache[min(cache)]

    def _aerial_grid_cb(self, message):
        stamp_ns = message.header.stamp.to_nsec()
        width = int(message.info.width)
        height = int(message.info.height)
        resolution = float(message.info.resolution)
        origin_x = float(message.info.origin.position.x)
        origin_y = float(message.info.origin.position.y)
        if (stamp_ns <= 0 or width <= 0 or height <= 0 or
                not math.isfinite(resolution) or resolution <= 0.0 or
                not all(math.isfinite(item) for item in (origin_x, origin_y)) or
                len(message.data) != width * height):
            return
        occupied = []
        for index, value in enumerate(message.data):
            if int(value) != 100:
                continue
            row, column = divmod(index, width)
            occupied.append([
                row, column,
                origin_x + (column + 0.5) * resolution,
                origin_y + (row + 0.5) * resolution,
            ])
        audit = {
            "stamp_ns": stamp_ns,
            "frame_id": message.header.frame_id.lstrip("/"),
            "width": width,
            "height": height,
            "resolution": resolution,
            "origin": [origin_x, origin_y],
            "occupied_cell_centers": occupied,
        }
        with self.lock:
            self.aerial_grid_audit_by_stamp[stamp_ns] = audit
            while len(self.aerial_grid_audit_by_stamp) > 256:
                del self.aerial_grid_audit_by_stamp[min(
                    self.aerial_grid_audit_by_stamp)]

    def _brick_stability_cb(self, message):
        try:
            payload = json.loads(message.data)
            if payload["state"] not in ("WAITING", "READY", "FAILED", "COMPLETE"):
                return
            if not math.isfinite(float(payload["ros_time"])):
                return
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.brick_stability_status = copy.deepcopy(payload)
            self.brick_stability_history.append(copy.deepcopy(payload))
            if len(self.brick_stability_history) > 2048:
                del self.brick_stability_history[0]
            if (payload.get("state") == "COMPLETE" and
                    payload.get("reason") == "T0_LATCHED" and
                    self.information_t0 is None):
                # Aerial launches perform their final PRE_TRIAL model check in
                # shared_world_preflight_gate, which atomically latches the
                # stability service before starting the P450 mission.
                self.information_t0 = {
                    "state": "ROBOT_EXECUTION",
                    "t0_ros_time": payload.get("t0_ros_time"),
                    "pretrial_stability": copy.deepcopy(payload),
                    "service_message":
                        "T0_LATCHED_BY_SHARED_WORLD_PREFLIGHT",
                }
                self.information_phase = "ROBOT_EXECUTION"

    def _startup_stow_cb(self, message):
        try:
            payload = json.loads(message.data)
            if payload["state"] not in (
                    "WAITING", "PREOPENING", "PREOPENED", "MOVING",
                    "READY", "FAILED"):
                return
            if not math.isfinite(float(payload["ros_time"])):
                return
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.startup_stow_status = copy.deepcopy(payload)
            self.startup_stow_history.append(copy.deepcopy(payload))
            if len(self.startup_stow_history) > 128:
                del self.startup_stow_history[0]

    def _handoff_audit_cb(self, message):
        try:
            payload = json.loads(message.data)
            if payload["state"] not in (
                    "RESTABILIZING", "RECOVERY_TRAJECTORY_COMPLETE",
                    "ANCHORED_RELEASED", "FAILED"):
                return
            if not math.isfinite(float(payload["ros_time"])):
                return
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.handoff_audit_history.append(copy.deepcopy(payload))
            if len(self.handoff_audit_history) > 64:
                del self.handoff_audit_history[0]

    def _pick_log_compat_audit_cb(self, message):
        try:
            payload = json.loads(message.data)
            if payload.get("normalized") is not True or \
                    payload.get("reason") != "CONTACT_QUALIFIED_ATTACHMENT":
                return
        except (TypeError, ValueError):
            return
        with self.lock:
            self.pick_log_compat_audit = copy.deepcopy(payload)

    def _baseline_quality_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if self._valid_side_up_contract(payload):
            with self.lock:
                first_contract = self.brick_contract_audit is None
                self.brick_contract_audit = copy.deepcopy(payload)
            if first_contract:
                rospy.loginfo(
                    "[BASELINE_BRICK_CONTRACT] side_up nominal=%s top=%s ",
                    payload["brick_nominal_dimensions"],
                    payload["brick_top_dimensions"],
                )
        try:
            key = (
                int(payload["measurement_stamp_secs"]),
                int(payload["measurement_stamp_nsecs"]),
                int(payload["source_seq"]),
            )
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.baseline_quality_by_key[key] = payload
            while len(self.baseline_quality_by_key) > 128:
                del self.baseline_quality_by_key[next(iter(
                    self.baseline_quality_by_key))]

    def _m1_quality_cb(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.aerial_quality_history.append(copy.deepcopy(payload))
            if len(self.aerial_quality_history) > 1024:
                del self.aerial_quality_history[0]
        self._baseline_quality_cb(message)

    @staticmethod
    def _valid_side_up_contract(payload):
        try:
            nominal = tuple(float(item) for item in
                            payload["brick_nominal_dimensions"])
            top = tuple(float(item) for item in
                        payload["brick_top_dimensions"])
            return bool(
                payload["brick_orientation_mode"] == "side_up" and
                nominal == (0.240, 0.115, 0.053) and
                top == (0.240, 0.053) and
                abs(float(payload["brick_vertical_height"]) - 0.115) < 1e-9 and
                abs(float(payload["brick_grasp_span"]) - 0.053) < 1e-9)
        except (KeyError, TypeError, ValueError):
            return False

    def _accepted_aerial_pose(self):
        if self.information_phase != "ROBOT_EXECUTION":
            return None
        accepted = super()._accepted_aerial_pose()
        if accepted is None:
            return None
        pose, status = accepted
        with self.lock:
            quality = copy.deepcopy(self.baseline_quality_by_key.get(_key(pose)))
        # Pose/quality source-key association remains the frozen Bridge/M4
        # authority.  This integration adapter records the physical contract
        # but must not introduce a second publisher-sequence gate.
        if quality is not None and self._valid_side_up_contract(quality):
            self.brick_contract_audit = quality
            if self._valid_frontend_audit(quality):
                self.accepted_frontend_audit = copy.deepcopy(quality)
        return pose, status

    @staticmethod
    def _valid_frontend_audit(payload):
        try:
            frontend = payload["frontend"]
            selected = frontend["selected_candidate"]
            return bool(
                payload["state"] == "VALID" and
                payload["mask_frontend"] == "rgb_shape_component" and
                frontend["mode"] == "rgb_shape_component" and
                int(frontend["accepted_candidate_count"]) >= 1 and
                int(frontend["mask_pixels"]) > 0 and
                math.isfinite(float(selected["score"])))
        except (KeyError, TypeError, ValueError):
            return False

    def _stability_ready(self):
        with self.lock:
            status = copy.deepcopy(self.brick_stability_status)
        return bool(status is not None and status.get("state") == "READY")

    def _require_stability_ready(self):
        with self.lock:
            status = copy.deepcopy(self.brick_stability_status)
        if status is None or status.get("state") != "READY":
            reason = (status or {}).get("reason", "NO_STATUS")
            raise RuntimeError("BRICK_STABILITY_FAILED: {}".format(reason))
        return status

    def _mark_information_t0(self):
        if self.information_t0 is not None:
            return self.information_t0
        pretrial = self._require_stability_ready()
        rospy.wait_for_service(
            "/baseline/brick_stability/mark_t0",
            timeout=self.timeouts["world_ready"])
        response = rospy.ServiceProxy(
            "/baseline/brick_stability/mark_t0", Trigger)()
        if not response.success:
            raise RuntimeError("INFORMATION_T0_REJECTED: {}".format(
                response.message))
        self.information_t0 = {
            "state": "ROBOT_EXECUTION",
            "t0_ros_time": rospy.Time.now().to_sec(),
            "pretrial_stability": pretrial,
            "service_message": response.message,
        }
        self.information_phase = "ROBOT_EXECUTION"
        self.brick_stability_at_release = copy.deepcopy(pretrial)
        self.stability_enforced = False
        self._phase("INFORMATION_T0_LATCHED")
        return self.information_t0

    def _target_truth_models(self):
        models = {"brick", "side_up_fixture"}
        scenario = getattr(self, "scenario", None)
        for obstacle in getattr(scenario, "obstacles", ()):
            models.add(obstacle.model)
        model_names = getattr(scenario, "model_names", {})
        if isinstance(model_names, dict) and model_names.get("brick"):
            models.add(model_names["brick"])
        return models

    def _model_state(self, name):
        if (self.information_phase == "ROBOT_EXECUTION" and
                name in self._target_truth_models()):
            raise RuntimeError(
                "TARGET_GT_FORBIDDEN_AFTER_T0: {}".format(name))
        return super()._model_state(name)

    def _require_frontend_audit(self):
        with self.lock:
            audit = copy.deepcopy(self.accepted_frontend_audit)
        if audit is None or not self._valid_frontend_audit(audit):
            raise RuntimeError("RGB_FRONTEND_AUDIT_MISSING")
        return audit

    def _wait(self, predicate, timeout, stage):
        if not self.stability_enforced:
            return super()._wait(predicate, timeout, stage)

        def stable_predicate():
            self._require_stability_ready()
            return predicate()

        return super()._wait(stable_predicate, timeout, stage)

    def _startup_stow_ready(self):
        with self.lock:
            status = copy.deepcopy(self.startup_stow_status)
        if status is not None and status.get("state") == "FAILED":
            raise RuntimeError("STARTUP_STOW_FAILED: {}".format(
                status.get("reason", "UNKNOWN")))
        return bool(status is not None and status.get("state") == "READY")

    def _simulation_start_cb(self, message):
        try:
            payload = json.loads(message.data)
            if payload["state"] not in (
                    "WAITING", "RELEASING", "READY", "FAILED"):
                return
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            self.simulation_start_status = copy.deepcopy(payload)
            self.simulation_start_history.append(copy.deepcopy(payload))
            if len(self.simulation_start_history) > 64:
                del self.simulation_start_history[0]

    def _simulation_start_ready(self):
        with self.lock:
            status = copy.deepcopy(self.simulation_start_status)
        if status is not None and status.get("state") == "FAILED":
            raise RuntimeError("PAUSED_SPAWN_FAILED: {}".format(
                status.get("reason", "UNKNOWN")))
        return bool(status is not None and status.get("state") == "READY")

    def _start_downstream(self):
        self._phase("PAUSING_GAZEBO_FOR_GROUND_INITIALIZATION")
        rospy.wait_for_service(
            "/gazebo/pause_physics",
            timeout=self.timeouts["downstream_ready"])
        rospy.ServiceProxy("/gazebo/pause_physics", Empty)()
        super()._start_downstream()
        self._wait(
            self._simulation_start_ready, self.timeouts["downstream_ready"],
            "paused_spawn_ready")
        self._phase("WAITING_STARTUP_STOW")
        self._wait(
            self._startup_stow_ready, self.startup_stow_timeout,
            "startup_stow_ready")
        self._phase("STARTUP_STOW_READY")

    def _run_aerial_source(self):
        self._phase("WAITING_BRICK_STABILITY")
        self._wait(
            self._stability_ready, self.timeouts["aerial_acquisition"],
            "brick_stability_preflight")
        self._phase("BRICK_STABILITY_READY")
        self._prepare_static_environment()
        # The source launch's shared_world_preflight gate performs the last
        # model-geometry check and then latches t0 before mission start.
        return super()._run_aerial_source()

    def _run_ground_source(self):
        self._phase("WAITING_BRICK_STABILITY")
        self._wait(
            self._stability_ready, self.timeouts["ground_discovery"],
            "brick_stability_preflight")
        self._phase("BRICK_STABILITY_READY")
        self._prepare_static_environment()
        self._mark_information_t0()
        return super()._run_ground_source()

    def _prepare_static_environment(self):
        """Freeze task geometry before the one-way t0 boundary.

        The inherited research harness historically spawned a traversal box
        or deleted an occluder after perception.  That is useful for a staged
        demo but is not a scientifically valid trial.  Final-baseline trials
        create/verify every configured obstacle while Ground Truth is still
        in PRE_TRIAL scope, then leave the world immutable during execution.
        """
        if self.static_environment_prepared:
            return
        obstacle_states = {}
        for obstacle in getattr(self.scenario, "obstacles", ()):
            obstacle_states[obstacle.model] = self._model_state(obstacle.model)
        traversal = self._traversal_obstacle()
        if traversal is not None and obstacle_states.get(traversal.model) is None:
            saved_finished = self.source_finished
            self.source_finished = time.monotonic()
            try:
                super()._spawn_traversal_obstacle()
            finally:
                self.source_finished = saved_finished
            obstacle_states[traversal.model] = self._model_state(traversal.model)
        missing = sorted(
            name for name, state in obstacle_states.items() if state is None)
        if missing:
            raise RuntimeError(
                "PRE_TRIAL_OBSTACLE_MISSING: {}".format(",".join(missing)))
        self.static_environment_audit = {
            "phase": "PRE_TRIAL_VALIDATION",
            "immutable_after_t0": True,
            "obstacles": obstacle_states,
        }
        self.static_environment_prepared = True
        self._phase("STATIC_ENVIRONMENT_READY")

    def _remove_occlusion_obstacles(self):
        """Preserve the pre-trial world; never mutate it after t0."""
        obstacles = self._occlusion_obstacles()
        self.occlusion_obstacle_audit.update({
            "required": bool(obstacles),
            "removed": False,
            "static_environment": True,
        })

    def _spawn_traversal_obstacle(self):
        """Runtime call-site becomes an audit-only no-op after pre-staging."""
        if not self.static_environment_prepared:
            raise RuntimeError("STATIC_ENVIRONMENT_NOT_PREPARED")
        obstacle = self._traversal_obstacle()
        if obstacle is None:
            self.traversal_obstacle_audit = {"required": False}
            return
        self.traversal_obstacle_audit.update({
            "required": True,
            "model": obstacle.model,
            "expected_pose": list(obstacle.pose),
            "expected_size": list(obstacle.size),
            "spawn_phase": "PRE_TRIAL_VALIDATION",
            "static_environment": True,
        })

    def _wait_occlusion_costmap_clear(self):
        # Occluders are part of the immutable scientific scene.  Their
        # post-t0 existence is established only by Ground sensor/costmap
        # evidence, never by a Gazebo model-state decision query.
        if self._occlusion_obstacles():
            self._wait_persistent_occlusion_evidence()
            return
        return super()._wait_occlusion_costmap_clear()

    def _wait_persistent_occlusion_evidence(self):
        """Keep Final Readiness O1 geometry authoritative for navigation.

        The immutable M3 scenario schema names O1 geometry ``occlusion`` and
        normally removes it before Ground handoff.  Final Simulation
        Readiness instead exercises one persistent, side-open obstacle: it
        must remain in Gazebo and be present in a post-aerial Ground costmap
        before M4 receives the one-shot coarse pose.
        """
        obstacles = self._occlusion_obstacles()
        if not obstacles or self.persistent_occlusion_ready:
            return
        after_wall = self.source_finished
        if after_wall is None:
            raise RuntimeError("persistent occlusion source time unavailable")
        rospy.wait_for_message("/scan", LaserScan, timeout=5.0)
        self._wait(
            lambda: all(self._costmap_contains(item, after_wall)
                        for item in obstacles),
            12.0, "persistent_occlusion_costmap")
        self.occlusion_obstacle_audit.update({
            "persistent_for_navigation": True,
            "costmap_observed_after_source": True,
            "costmap_frame": self.latest_costmap.header.frame_id,
            "evidence_source": "GROUND_COSTMAP",
        })
        self.persistent_occlusion_ready = True
        self._phase("PERSISTENT_OCCLUSION_READY")

    def _publish_coarse_once(self):
        self._require_frontend_audit()
        self.brick_stability_at_release = copy.deepcopy(
            (self.information_t0 or {}).get("pretrial_stability"))
        self._wait_persistent_occlusion_evidence()
        super()._publish_coarse_once()

    def _start_child(self, name, launch_file, arguments=None, package=None):
        arguments = list(arguments or [])
        if name == "source" and launch_file == "m5_step3_aerial_source.launch":
            arguments.extend((
                "brick_length:=0.240",
                "brick_width:=0.115",
                "brick_height:=0.053",
                "brick_orientation_mode:=side_up",
            ))
        return super()._start_child(name, launch_file, arguments, package)

    def _build_result(self):
        # Everything below this boundary is terminal, output-only evaluation;
        # no command or state-machine transition consumes the returned data.
        self.information_phase = "EVALUATOR"
        result = super()._build_result()
        approach = result.get("approach_status") or {}
        candidates = list(approach.get("rejected_candidates") or [])
        if isinstance(approach.get("selected_candidate"), dict):
            candidates.append(approach["selected_candidate"])
        stamps = set()
        for candidate in candidates:
            aerial = candidate.get("aerial") or {}
            try:
                stamp_ns = int(aerial["map_stamp_ns"])
            except (KeyError, TypeError, ValueError):
                continue
            if stamp_ns > 0:
                stamps.add(stamp_ns)
        with self.lock:
            grid_audits = [copy.deepcopy(
                self.aerial_grid_audit_by_stamp[stamp])
                for stamp in sorted(stamps)
                if stamp in self.aerial_grid_audit_by_stamp]
            scan_audits = copy.deepcopy(self.navigation_scan_filter_audit)
        scan_filter_summary = {
            "pair_count": len(scan_audits),
            "max_raw_finite_point_count": max(
                (item["raw_finite_point_count"] for item in scan_audits),
                default=0),
            "max_filtered_finite_point_count": max(
                (item["filtered_finite_point_count"]
                 for item in scan_audits), default=0),
            "max_removed_self_point_count": max(
                (item["removed_self_point_count"] for item in scan_audits),
                default=0),
            "total_removed_self_point_count": sum(
                item["removed_self_point_count"] for item in scan_audits),
            "latest_pair": scan_audits[-1] if scan_audits else None,
        }
        result["brick_contract"] = self.brick_contract_audit
        result["aerial_quality_history"] = self.aerial_quality_history
        result["accepted_frontend_audit"] = self.accepted_frontend_audit
        result["brick_stability_at_release"] = self.brick_stability_at_release
        result["brick_stability_status"] = self.brick_stability_status
        result["brick_stability_history"] = self.brick_stability_history
        result["information_t0"] = self.information_t0
        result["information_phase"] = self.information_phase
        result["static_environment_audit"] = self.static_environment_audit
        result["startup_stow_status"] = self.startup_stow_status
        result["startup_stow_history"] = self.startup_stow_history
        result["simulation_start_status"] = self.simulation_start_status
        result["simulation_start_history"] = self.simulation_start_history
        result["handoff_audit_history"] = self.handoff_audit_history
        result["pick_log_compat_audit"] = self.pick_log_compat_audit
        result["side_up_fixture"] = self._model_state("side_up_fixture")
        result["approach_aerial_grid_audits"] = grid_audits
        result["navigation_scan_self_filter"] = scan_filter_summary
        result["navigation_trace"] = copy.deepcopy(self.navigation_trace)
        result["runtime_shortcuts_forbidden"] = [
            "/gazebo/set_model_configuration",
            "controller_stable_pose_relay",
            "delete_respawn_ground_model",
        ]
        return result


if __name__ == "__main__":
    rospy.init_node("system_baseline_trial_orchestrator")
    BaselineTrialOrchestrator().run()
