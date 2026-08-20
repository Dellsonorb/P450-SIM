#!/usr/bin/env python3
"""Validate one M5 Gazebo scene against its real obstacle geometry."""

import copy
import json
import os
from pathlib import Path
import sys
import threading
import time

from gazebo_msgs.srv import GetModelState
import numpy as np
from nav_msgs.msg import OccupancyGrid
import rospy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml


class M5SmokeMonitor:
    def __init__(self):
        self.scenario_id = rospy.get_param("~scenario")
        self.output_file = Path(rospy.get_param("~output_file"))
        scenario_file = Path(rospy.get_param("~scenario_file"))
        document = yaml.safe_load(scenario_file.read_text(encoding="utf-8"))
        matches = [
            item for item in document["scenarios"] if item["id"] == self.scenario_id
        ]
        if len(matches) != 1:
            raise ValueError("unknown or duplicate M5 scenario {}".format(self.scenario_id))
        self.scenario = matches[0]
        self.timeout = float(document["timeout"])
        self.started = time.monotonic()
        self.lock = threading.RLock()
        self.latest_status = None
        self.maps_by_stamp = {}
        self.statuses_by_stamp = {}
        self.adapter_status = None
        self.lidar_tf_status = None
        self.viewpoint_state = None
        self.cloud_frame = None
        self.cloud_stamp = None
        self.models_ready = False
        self.mission_started = False
        self.history = []
        self.sampling_status_counts = {}
        self.last_evaluation = None
        rospy.Subscriber("/m5/aerial_traversability", OccupancyGrid,
                         self._map_callback, queue_size=2)
        rospy.Subscriber("/m5/status", String, self._status_callback, queue_size=20)
        rospy.Subscriber("/m5/adapter_status", String,
                         self._adapter_callback, queue_size=20)
        rospy.Subscriber("/m5/lidar_tf_status", String,
                         self._tf_callback, queue_size=5)
        rospy.Subscriber("/m1/viewpoint_state", String,
                         self._viewpoint_callback, queue_size=10)
        rospy.Subscriber("/m5/aerial_points", PointCloud2,
                         self._cloud_callback, queue_size=2)

    @staticmethod
    def _json_payload(message):
        try:
            payload = json.loads(message.data)
            return payload if isinstance(payload, dict) else None
        except (TypeError, ValueError):
            return None

    @staticmethod
    def _stamp_key(stamp):
        if hasattr(stamp, "to_nsec"):
            return int(stamp.to_nsec())
        value = float(stamp)
        if not np.isfinite(value) or value < 0.0:
            return None
        return int(round(value * 1.0e9))

    @staticmethod
    def _trim_stamp_cache(cache, limit=64):
        for key in sorted(cache)[:-limit]:
            del cache[key]

    def _map_callback(self, message):
        key = self._stamp_key(message.header.stamp)
        with self.lock:
            self.maps_by_stamp[key] = copy.deepcopy(message)
            self._trim_stamp_cache(self.maps_by_stamp)

    def _status_callback(self, message):
        payload = self._json_payload(message)
        if payload is None:
            return
        with self.lock:
            self.latest_status = payload
            if self.viewpoint_state == "SAMPLING:m5_fixed_view":
                label = "{}:{}".format(
                    payload.get("state", "UNKNOWN"),
                    payload.get("reason", "UNKNOWN"),
                )
                self.sampling_status_counts[label] = (
                    self.sampling_status_counts.get(label, 0) + 1
                )
            if payload.get("state") == "VALID":
                key = self._stamp_key(payload.get("source_stamp", -1.0))
                if key is not None:
                    self.statuses_by_stamp[key] = copy.deepcopy(payload)
                    self._trim_stamp_cache(self.statuses_by_stamp)
            self.history.append(copy.deepcopy(payload))
            self.history = self.history[-100:]

    def _adapter_callback(self, message):
        payload = self._json_payload(message)
        if payload is not None:
            with self.lock:
                self.adapter_status = payload

    def _tf_callback(self, message):
        payload = self._json_payload(message)
        if payload is not None:
            with self.lock:
                self.lidar_tf_status = payload

    def _viewpoint_callback(self, message):
        with self.lock:
            self.viewpoint_state = message.data

    def _cloud_callback(self, message):
        with self.lock:
            self.cloud_frame = message.header.frame_id.lstrip("/")
            self.cloud_stamp = message.header.stamp.to_sec()

    def _wait_for_models_and_start(self, deadline):
        try:
            remaining = max(0.1, deadline - time.monotonic())
            rospy.wait_for_service("/gazebo/get_model_state", timeout=remaining)
            get_model_state = rospy.ServiceProxy(
                "/gazebo/get_model_state", GetModelState
            )
            while time.monotonic() < deadline and not rospy.is_shutdown():
                states = [get_model_state(name, "world") for name in self.scenario["expected_models"]]
                if all(state.success for state in states):
                    self.models_ready = True
                    break
                time.sleep(0.1)
            if not self.models_ready:
                return "MODELS_NOT_READY"
            remaining = max(0.1, deadline - time.monotonic())
            rospy.wait_for_service(
                "/m1_aerial_viewpoint_mission/start", timeout=remaining
            )
            response = rospy.ServiceProxy(
                "/m1_aerial_viewpoint_mission/start", Trigger
            )()
            if not response.success:
                return "MISSION_START_REJECTED:{}".format(response.message)
            self.mission_started = True
            return "VALID"
        except (rospy.ROSException, rospy.ServiceException) as error:
            return "STARTUP_SERVICE_FAILED:{}".format(error)

    @staticmethod
    def _region_mask(message, bounds):
        origin = message.info.origin.position
        columns = np.arange(message.info.width, dtype=np.float64)
        rows = np.arange(message.info.height, dtype=np.float64)
        xs = origin.x + (columns + 0.5) * message.info.resolution
        ys = origin.y + (rows + 0.5) * message.info.resolution
        xx, yy = np.meshgrid(xs, ys)
        x_min, x_max, y_min, y_max = (float(value) for value in bounds)
        return (xx >= x_min) & (xx <= x_max) & (yy >= y_min) & (yy <= y_max)

    def _evaluate(self, message, status):
        values = np.asarray(message.data, dtype=np.int16).reshape(
            (message.info.height, message.info.width)
        )
        failures = []
        occupied_overlap = {}
        occupied_free_ratio = {}
        free_probe_ratio = {}
        for region in self.scenario["expected"]["occupied_regions"]:
            mask = self._region_mask(message, region["bounds"])
            cell_count = int(np.count_nonzero(mask))
            overlap = (
                float(np.count_nonzero(values[mask] == 100)) / cell_count
                if cell_count else 0.0
            )
            free_ratio = (
                float(np.count_nonzero(values[mask] == 0)) / cell_count
                if cell_count else 1.0
            )
            occupied_overlap[region["id"]] = overlap
            occupied_free_ratio[region["id"]] = free_ratio
            if overlap < float(region["min_occupied_overlap"]):
                failures.append("LOW_OCCUPIED_OVERLAP:{}".format(region["id"]))
            if free_ratio > float(region["max_free_ratio"]):
                failures.append("FALSE_FREE:{}".format(region["id"]))
        for region in self.scenario["expected"]["free_regions"]:
            mask = self._region_mask(message, region["bounds"])
            cell_count = int(np.count_nonzero(mask))
            ratio = (
                float(np.count_nonzero(values[mask] == 0)) / cell_count
                if cell_count else 0.0
            )
            free_probe_ratio[region["id"]] = ratio
            if ratio < float(region["min_free_probe_ratio"]):
                failures.append("LOW_FREE_EVIDENCE:{}".format(region["id"]))
        max_occupied = self.scenario["expected"].get(
            "max_unexplained_occupied_cells"
        )
        occupied_count = int(np.count_nonzero(values == 100))
        if max_occupied is not None and occupied_count > int(max_occupied):
            failures.append("UNEXPLAINED_OCCUPIED")
        with self.lock:
            viewpoint_state = self.viewpoint_state
            cloud_frame = self.cloud_frame
            adapter_status = copy.deepcopy(self.adapter_status)
            lidar_tf_status = copy.deepcopy(self.lidar_tf_status)
        if viewpoint_state != "SAMPLING:m5_fixed_view":
            failures.append("NOT_SAMPLING")
        if cloud_frame != "uav1/lidar_link":
            failures.append("INVALID_CLOUD_FRAME")
        if not adapter_status or adapter_status.get("state") != "PUBLISHED":
            failures.append("ADAPTER_NOT_PUBLISHED")
        if not lidar_tf_status or lidar_tf_status.get("state") not in (
            "REUSED", "FALLBACK_PUBLISHED"
        ):
            failures.append("LIDAR_TF_NOT_READY")
        if status.get("state") != "VALID" or not status.get("plane_valid"):
            failures.append("MAPPER_NOT_VALID")
        if status.get("ray_carving_enabled") is not False:
            failures.append("RAY_CARVING_POLICY_VIOLATION")
        if status.get("free_semantics") != "aerially_observed_geometric_free":
            failures.append("FREE_SEMANTICS_MISMATCH")
        source_stamp = float(status.get("source_stamp", -1.0))
        if abs(source_stamp - message.header.stamp.to_sec()) > 1e-5:
            failures.append("MAP_STATUS_STAMP_MISMATCH")
        return {
            "scenario_id": self.scenario_id,
            "terminal_state": "PASSED" if not failures else "FAILED",
            "failures": failures,
            "source_stamp": source_stamp,
            "map_stamp": message.header.stamp.to_sec(),
            "cloud_frame": cloud_frame,
            "map_frame": message.header.frame_id,
            "pointcloud_type": "sensor_msgs/PointCloud2",
            "plane_inlier_count": int(status.get("plane_inlier_count", 0)),
            "plane_inlier_ratio": status.get("plane_inlier_ratio"),
            "plane_residual": status.get("plane_residual"),
            "plane_normal": status.get("plane_normal"),
            "evidence_frame_count": int(status.get("evidence_frame_count", 0)),
            "free_count": int(np.count_nonzero(values == 0)),
            "occupied_count": occupied_count,
            "unknown_count": int(np.count_nonzero(values == -1)),
            "occupied_overlap": occupied_overlap,
            "occupied_region_free_ratio": occupied_free_ratio,
            "free_probe_ratio": free_probe_ratio,
            "expected_models": list(self.scenario["expected_models"]),
            "models_ready": self.models_ready,
            "mission_started": self.mission_started,
            "viewpoint_state": viewpoint_state,
            "adapter_status": adapter_status,
            "lidar_tf_status": lidar_tf_status,
            "mapper_status": status,
            "elapsed_wall_time": time.monotonic() - self.started,
        }

    def _write(self, payload):
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.output_file.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        os.replace(str(temporary), str(self.output_file))

    def run(self):
        deadline = self.started + self.timeout
        while rospy.Time.now().to_sec() <= 0.0 and time.monotonic() < deadline:
            time.sleep(0.05)
        startup = self._wait_for_models_and_start(deadline)
        if startup != "VALID":
            self._write({
                "scenario_id": self.scenario_id,
                "terminal_state": "FAILED",
                "failures": [startup],
                "elapsed_wall_time": time.monotonic() - self.started,
            })
            return False
        while time.monotonic() < deadline and not rospy.is_shutdown():
            with self.lock:
                viewpoint_state = self.viewpoint_state
                common_stamps = set(self.maps_by_stamp).intersection(
                    self.statuses_by_stamp
                )
                if common_stamps:
                    selected_stamp = max(common_stamps)
                    message = copy.deepcopy(self.maps_by_stamp[selected_stamp])
                    status = copy.deepcopy(
                        self.statuses_by_stamp[selected_stamp]
                    )
                else:
                    message = None
                    status = None
            if (
                message is not None
                and status is not None
                and status.get("state") == "VALID"
                and int(status.get("evidence_frame_count", 0)) >= 4
                and viewpoint_state == "SAMPLING:m5_fixed_view"
                and abs(float(status.get("source_stamp", -1.0))
                        - message.header.stamp.to_sec()) <= 1e-5
            ):
                payload = self._evaluate(message, status)
                self.last_evaluation = copy.deepcopy(payload)
                if payload["terminal_state"] == "PASSED":
                    self._write(payload)
                    return True
            time.sleep(0.05)
        with self.lock:
            history = copy.deepcopy(self.history)
            sampling_status_counts = dict(self.sampling_status_counts)
        if self.last_evaluation is None:
            terminal = {
                "scenario_id": self.scenario_id,
                "terminal_state": "FAILED",
                "failures": ["TIMEOUT"],
            }
        else:
            terminal = copy.deepcopy(self.last_evaluation)
            terminal["terminal_state"] = "FAILED"
            terminal["failures"] = list(terminal["failures"]) + [
                "TIMEOUT_BEFORE_GEOMETRY_MATCH"
            ]
        terminal["latest_status"] = history[-1] if history else None
        terminal["status_history_tail"] = history[-10:]
        terminal["sampling_status_counts"] = sampling_status_counts
        terminal["elapsed_wall_time"] = time.monotonic() - self.started
        self._write(terminal)
        return False


def main():
    rospy.init_node("m5_smoke_monitor")
    monitor = M5SmokeMonitor()
    passed = monitor.run()
    rospy.signal_shutdown("M5 smoke terminal")
    return 0 if passed else 2


if __name__ == "__main__":
    sys.exit(main())
