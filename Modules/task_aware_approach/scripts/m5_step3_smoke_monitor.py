#!/usr/bin/env python3
"""Record exact per-view M5 map/status pairs and frozen M4 decisions."""

import copy
import hashlib
import json
import os
import pathlib
import threading
import time

import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String


class M5Step3SmokeMonitor:
    def __init__(self):
        self.output = pathlib.Path(rospy.get_param("~output_file"))
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.maps = {}
        self.statuses = {}
        self.matched_pairs = set()
        self.view_snapshots = {}
        self.status_history = []
        self.sequence_history = []
        self.feasibility_history = []
        self.subscribers = (
            rospy.Subscriber(
                "/m5/aerial_traversability", OccupancyGrid,
                self._map_cb, queue_size=512),
            rospy.Subscriber(
                "/m5/status", String, self._status_cb, queue_size=512),
            rospy.Subscriber(
                "/m1/viewpoint_sequence_status", String,
                self._sequence_cb, queue_size=128),
            rospy.Subscriber(
                "/m4/task_feasibility", String,
                self._feasibility_cb, queue_size=30),
        )
        rospy.on_shutdown(self.write)

    @staticmethod
    def _payload(message):
        try:
            payload = json.loads(message.data)
            return payload if isinstance(payload, dict) else None
        except (TypeError, ValueError):
            return None

    @staticmethod
    def _bounded(cache, key, value, maximum=256):
        cache[key] = value
        while len(cache) > maximum:
            cache.pop(min(cache))

    @staticmethod
    def _indices_hash(indices):
        encoded = ",".join(str(item) for item in indices).encode("ascii")
        return hashlib.sha256(encoded).hexdigest()

    def _map_cb(self, message):
        key = int(message.header.stamp.to_nsec())
        if key <= 0:
            return
        values = tuple(int(value) for value in message.data)
        free_indices = [
            index for index, value in enumerate(values) if value == 0
        ]
        occupied_indices = [
            index for index, value in enumerate(values) if value == 100
        ]
        record = {
            "stamp_ns": key,
            "frame_id": message.header.frame_id,
            "width": int(message.info.width),
            "height": int(message.info.height),
            "resolution": float(message.info.resolution),
            "origin": [float(message.info.origin.position.x),
                       float(message.info.origin.position.y)],
            "free_count": len(free_indices),
            "free_indices": free_indices,
            "free_index_sha256": self._indices_hash(free_indices),
            "occupied_count": len(occupied_indices),
            "unknown_count": sum(value == -1 for value in values),
            "occupied_indices": occupied_indices,
            "occupied_index_sha256": self._indices_hash(occupied_indices),
            "received_wall": time.monotonic(),
        }
        with self.lock:
            self._bounded(self.maps, key, record)
            self._match_locked(key)

    def _status_cb(self, message):
        payload = self._payload(message)
        if payload is None:
            return
        record = copy.deepcopy(payload)
        record["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            self.status_history.append(record)
            if len(self.status_history) > 1024:
                del self.status_history[0]
            try:
                key = int(round(float(payload["source_stamp"]) * 1000000000))
            except (KeyError, TypeError, ValueError):
                return
            if key > 0:
                self._bounded(self.statuses, key, record)
                self._match_locked(key)

    def _match_locked(self, key):
        if key not in self.maps or key not in self.statuses:
            return
        status = self.statuses[key]
        if status.get("state") != "VALID" or \
                status.get("multi_view_mode") is not True:
            return
        try:
            mission_generation = int(status["mission_generation"])
        except (KeyError, TypeError, ValueError):
            return
        if mission_generation <= 0:
            return
        view = status.get("active_viewpoint")
        if not isinstance(view, str) or not view:
            return
        snapshot = copy.deepcopy(self.maps[key])
        snapshot["status"] = copy.deepcopy(status)
        snapshot["mission_generation"] = mission_generation
        snapshot["exact_pair"] = True
        snapshot["monitor_wall_elapsed"] = time.monotonic() - self.started
        self.matched_pairs.add(key)
        previous = self.view_snapshots.get(view)
        if previous is None or key > int(previous["stamp_ns"]):
            self.view_snapshots[view] = snapshot

    def _sequence_cb(self, message):
        payload = self._payload(message)
        if payload is None:
            return
        record = copy.deepcopy(payload)
        record["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            self.sequence_history.append(record)
            if len(self.sequence_history) > 256:
                del self.sequence_history[0]

    def _feasibility_cb(self, message):
        payload = self._payload(message)
        if payload is None:
            return
        record = copy.deepcopy(payload)
        record["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            self.feasibility_history.append(record)

    def _build(self):
        with self.lock:
            snapshots = copy.deepcopy(self.view_snapshots)
            matched = sorted(self.matched_pairs)
            statuses = copy.deepcopy(self.status_history)
            sequences = copy.deepcopy(self.sequence_history)
            feasibility = copy.deepcopy(self.feasibility_history)
        terminal = next((item for item in reversed(feasibility)
                         if item.get("state") in ("SELECTED", "REJECTED")), None)
        return {
            "state": "RECORDED",
            "matched_pair_stamps_ns": matched,
            "matched_pair_count": len(matched),
            "view_snapshots": snapshots,
            "status_history": statuses,
            "viewpoint_sequence_history": sequences,
            "terminal_feasibility": terminal,
        }

    def write(self):
        self.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.output.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(self._build(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        os.replace(str(temporary), str(self.output))


def main():
    rospy.init_node("m5_step3_smoke_monitor")
    M5Step3SmokeMonitor()
    rospy.spin()


if __name__ == "__main__":
    main()
