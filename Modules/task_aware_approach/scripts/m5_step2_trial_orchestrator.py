#!/usr/bin/env python3
"""M5-only runtime adapter around the frozen M3 Ground orchestration."""

import copy
import importlib.util
import json
import pathlib
import subprocess
import time

import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _load_frozen_orchestrator():
    package = pathlib.Path(subprocess.check_output(
        ["rospack", "find", "ground_aerial_benchmark"],
        text=True).strip())
    source = package / "scripts" / "m3_trial_orchestrator.py"
    specification = importlib.util.spec_from_file_location(
        "m5_frozen_m3_trial_orchestrator", str(source))
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module.M3TrialOrchestrator, module._key


M3TrialOrchestrator, _key = _load_frozen_orchestrator()


class M5Step2TrialOrchestrator(M3TrialOrchestrator):
    """Change process wiring/model alias only; never Ground algorithms."""

    P450_MODEL = "p450_D435i_mid360_0"

    def __init__(self):
        self.m5_maps = {}
        self.m5_statuses = {}
        self.m5_status_history = []
        self.m5_pair_audit = None
        self.landing_attempted = False
        self.internal_approach_status = None
        super().__init__()
        if self.strategy != "aerial" or self.downstream_mode != "task_aware":
            raise ValueError("M5 Step 2 accepts only aerial/task_aware")
        self.downstream_package = "task_aware_approach"
        self.downstream_launch = "m5_step2_ground_downstream.launch"
        self.quiescence_publisher = rospy.Publisher(
            "/m5/aerial_source_quiesced", String, queue_size=1)
        self.quiesce_aerial_sensors = rospy.ServiceProxy(
            "/m5/quiesce_aerial_sensors", Trigger)

    def _subscribe(self):
        super()._subscribe()
        self.subscribers.extend((
            rospy.Subscriber(
                "/m5/aerial_traversability", OccupancyGrid,
                self._m5_map_cb, queue_size=10),
            rospy.Subscriber(
                "/m5/status", String, self._m5_status_cb, queue_size=30),
            rospy.Subscriber(
                "/m5/internal_approach_status", String,
                self._internal_approach_status_cb, queue_size=20),
        ))

    def _internal_approach_status_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.internal_approach_status = payload

    @staticmethod
    def _bounded(cache, key, value, maximum=128):
        cache[key] = value
        while len(cache) > maximum:
            cache.pop(min(cache))

    def _m5_map_cb(self, message):
        stamp_ns = int(message.header.stamp.to_nsec())
        if stamp_ns <= 0:
            return
        with self.lock:
            self._bounded(self.m5_maps, stamp_ns, {
                "received_wall": time.monotonic(),
                "frame_id": message.header.frame_id,
                "width": int(message.info.width),
                "height": int(message.info.height),
                "resolution": float(message.info.resolution),
            })

    def _m5_status_cb(self, message):
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict) or "source_stamp" not in payload:
                return
            stamp_ns = int(round(float(payload["source_stamp"]) * 1000000000))
            if stamp_ns <= 0:
                return
        except (TypeError, ValueError):
            return
        record = copy.deepcopy(payload)
        record["received_wall"] = time.monotonic()
        with self.lock:
            self._bounded(self.m5_statuses, stamp_ns, record)
            self.m5_status_history.append(record)
            if len(self.m5_status_history) > 256:
                del self.m5_status_history[0]

    def _model_state(self, name):
        actual = self.P450_MODEL if name == "p450_D435i_0" else name
        return super()._model_state(actual)

    def _latest_m5_pair_after(self, after_wall):
        with self.lock:
            matches = sorted(
                set(self.m5_maps).intersection(self.m5_statuses), reverse=True)
            for stamp_ns in matches:
                grid = copy.deepcopy(self.m5_maps[stamp_ns])
                status = copy.deepcopy(self.m5_statuses[stamp_ns])
                if (grid["received_wall"] <= after_wall or
                        status["received_wall"] <= after_wall or
                        status.get("state") != "VALID"):
                    continue
                if self._traversal_obstacle() is not None and \
                        int(status.get("occupied_count", 0)) <= 0:
                    continue
                return {
                    "stamp_ns": stamp_ns,
                    "map": grid,
                    "status": status,
                    "exact_pair": True,
                }
        return None

    def _wait_m5_pair_after_obstacle(self):
        after_wall = self.traversal_spawned_wall or self.source_started
        pair = [None]

        def ready():
            pair[0] = self._latest_m5_pair_after(after_wall)
            return pair[0] is not None

        self._wait(ready, self.timeouts["aerial_acquisition"],
                   "m5_aerial_pair_after_obstacle")
        self.m5_pair_audit = pair[0]
        self._phase("M5_AERIAL_EVIDENCE_READY")

    def _refresh_ground_costmap_after_spawn(self):
        """Force the frozen obstacle layer to ingest a staged Gazebo model."""
        if self._traversal_obstacle() is None:
            return
        rospy.wait_for_service("/move_base/clear_costmaps", timeout=5.0)
        self.clear_costmaps()
        self.traversal_obstacle_audit.update({
            "clear_costmaps_called": True,
            "clear_costmaps_wall_elapsed": self._elapsed(),
        })

    def _audit_ground_costmap_after_spawn(self):
        """Require a live Ground map, without conflating it with aerial BEV.

        The fixed M5 obstacle can be below the horizontal Ground laser plane.
        Its absence from that scan is therefore audit evidence, not permission
        to discard the independently measured aerial obstacle.  M4 still runs
        the unchanged Ground costmap, make_plan and footprint hard gates after
        this audit.
        """
        if self._traversal_obstacle() is None:
            return

        def updated_after_spawn():
            with self.lock:
                received = self.latest_costmap_received
            return received is not None and received > self.traversal_spawned_wall

        self._wait(updated_after_spawn, 5.0,
                   "ground_costmap_update_after_spawn")
        observed = bool(self._costmap_contains_obstacle())
        self.traversal_obstacle_audit.update({
            "costmap_updated_after_spawn": True,
            "costmap_observed": observed,
            "costmap_frame": self.latest_costmap.header.frame_id,
            "ground_costmap_role": "INDEPENDENT_FINAL_SAFETY_GATE",
            "observation_semantics": (
                "GROUND_SCAN_OBSERVED" if observed else
                "NOT_OBSERVED_BY_GROUND_SCAN_AERIAL_EVIDENCE_RETAINED"),
        })
        self._phase("GROUND_COSTMAP_AUDITED",
                    "OBSERVED" if observed else "NOT_OBSERVED")

    def _run_aerial_source(self):
        self._start_downstream()
        self.source_started = time.monotonic()
        self._phase("AERIAL_PERCEPTION")
        # Unlike the inherited M3 benchmark, M5 is responsible for observing
        # traversal geometry.  Stage the exact same Gazebo obstacle before the
        # aerial mission so the frozen mapper sees it throughout flight and
        # fixed-viewpoint sampling, rather than for one partial LiDAR scan.
        # The inherited helper uses source_finished only to express staging
        # time in its audit, so bind it temporarily to source start here.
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
            "sample_duration:=480.0",
        ]
        self._start_child(
            "source", "m5_step2_aerial_source.launch", arguments,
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
        self.source_finished = time.monotonic()

        self._remove_occlusion_obstacles()
        self._wait_m5_pair_after_obstacle()
        self._wait_occlusion_costmap_clear()
        self._publish_coarse_once()
        return True

    def _land_and_stop_source(self):
        if self.landing_attempted:
            return
        self.landing_attempted = True
        if "source" in self.children:
            self._abort_and_land_p450()
            self._stop_child("source")

    def _land_source_for_ground_handoff(self):
        if self.landing_attempted:
            return
        self.landing_attempted = True
        if "source" in self.children:
            self._abort_and_land_p450()
            rospy.wait_for_service(
                "/m5/quiesce_aerial_sensors", timeout=5.0)
            response = self.quiesce_aerial_sensors()
            self.landing_audit["sensor_quiesce_success"] = bool(
                response.success)
            self.landing_audit["sensor_quiesce_message"] = response.message
            if not response.success:
                raise RuntimeError(
                    "P450 sensor quiescence failed: " + response.message)
            # Match the frozen M3 post-landing lifecycle: once all M1/M5
            # evidence is captured, stop PX4/MAVROS and the aerial ROS
            # processing graph.  The landed model remains in Gazebo, with
            # its seven sensors inactive, so Ground owns the compute budget.
            self._stop_child("source")

    def _quiesce_source_after_decision(self):
        """Hold Ground ARRIVED while P450 lands and its source exits."""
        self._wait(
            lambda: (self.internal_approach_status or {}).get("state") in
            ("ARRIVED", "REJECTED", "NAVIGATION_FAILED"),
            self.timeouts["ground_task"], "m5_final_approach_decision")
        decision_status = copy.deepcopy(self.internal_approach_status)
        decision = decision_status.get("state")
        self._land_source_for_ground_handoff()
        self.landing_audit["mode"] = \
            "SAFE_LAND_AND_SENSOR_QUIESCE_BEFORE_GROUND_HANDOFF"
        self.landing_audit["decision_state"] = decision
        if decision == "ARRIVED":
            release = {
                "state": "QUIESCED",
                "source_seq": int(decision_status["source_seq"]),
                "measurement_stamp_secs": int(
                    decision_status["measurement_stamp_secs"]),
                "measurement_stamp_nsecs": int(
                    decision_status["measurement_stamp_nsecs"]),
            }
            self.quiescence_publisher.publish(String(
                data=json.dumps(release, sort_keys=True)))
        self._phase("M5_SOURCE_QUIESCED", decision)

    def _run_downstream(self):
        self._quiesce_source_after_decision()
        return super()._run_downstream()

    def _build_result(self):
        result = super()._build_result()
        result.update({
            "m5_step2": True,
            "m5_p450_model": self.P450_MODEL,
            "m5_exact_pair": self.m5_pair_audit,
            "m5_status_history": self.m5_status_history,
        })
        return result

    def _cleanup(self):
        if "source" in self.children and not self.landing_attempted and \
                not rospy.is_shutdown():
            try:
                self._land_and_stop_source()
            except (RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
                rospy.logerr("[M5_STEP2] fail-safe landing failed: %s", error)
        super()._cleanup()


def main():
    rospy.init_node("m5_step2_trial_orchestrator")
    return M5Step2TrialOrchestrator().run()


if __name__ == "__main__":
    raise SystemExit(main())
