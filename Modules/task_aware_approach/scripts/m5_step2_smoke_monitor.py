#!/usr/bin/env python3
"""Capture exact M5 map/status pairing and candidate aerial audits."""

import copy
import json
import os
import pathlib
import threading
import time

import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String


class M5Step2SmokeMonitor:
    def __init__(self):
        self.output = pathlib.Path(rospy.get_param("~output_file"))
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.maps = {}
        self.statuses = {}
        self.status_history = []
        self.feasibility_history = []
        self.subscribers = (
            rospy.Subscriber(
                "/m5/aerial_traversability", OccupancyGrid,
                self._map_cb, queue_size=512),
            rospy.Subscriber(
                "/m5/status", String, self._status_cb, queue_size=512),
            rospy.Subscriber(
                "/m4/task_feasibility", String,
                self._feasibility_cb, queue_size=30),
        )
        rospy.on_shutdown(self.write)

    @staticmethod
    def _bounded(cache, key, value, maximum=256):
        cache[key] = value
        while len(cache) > maximum:
            cache.pop(min(cache))

    @staticmethod
    def _payload(message):
        try:
            payload = json.loads(message.data)
            return payload if isinstance(payload, dict) else None
        except (TypeError, ValueError):
            return None

    def _map_cb(self, message):
        key = int(message.header.stamp.to_nsec())
        if key <= 0:
            return
        values = tuple(int(value) for value in message.data)
        width = int(message.info.width)
        resolution = float(message.info.resolution)
        origin_x = float(message.info.origin.position.x)
        origin_y = float(message.info.origin.position.y)
        occupied = []
        for index, value in enumerate(values):
            if value != 100:
                continue
            row, column = divmod(index, width)
            occupied.append((
                origin_x + (column + 0.5) * resolution,
                origin_y + (row + 0.5) * resolution,
            ))
        occupied_bounds = (None if not occupied else [
            min(point[0] for point in occupied),
            max(point[0] for point in occupied),
            min(point[1] for point in occupied),
            max(point[1] for point in occupied),
        ])
        occupied_centroid = (None if not occupied else [
            sum(point[0] for point in occupied) / len(occupied),
            sum(point[1] for point in occupied) / len(occupied),
        ])
        record = {
            "stamp_ns": key,
            "frame_id": message.header.frame_id,
            "width": width,
            "height": int(message.info.height),
            "resolution": resolution,
            "origin": [message.info.origin.position.x,
                       message.info.origin.position.y,
                       message.info.origin.position.z],
            "free_count": sum(value == 0 for value in values),
            "occupied_count": sum(value == 100 for value in values),
            "unknown_count": sum(value == -1 for value in values),
            "occupied_bounds": occupied_bounds,
            "occupied_centroid": occupied_centroid,
            "monitor_wall_elapsed": time.monotonic() - self.started,
        }
        with self.lock:
            self._bounded(self.maps, key, record)

    def _status_cb(self, message):
        payload = self._payload(message)
        if payload is None:
            return
        payload = copy.deepcopy(payload)
        payload["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            self.status_history.append(payload)
            if len(self.status_history) > 512:
                del self.status_history[0]
            try:
                key = int(round(float(payload["source_stamp"]) * 1000000000))
            except (KeyError, TypeError, ValueError):
                return
            if key > 0:
                self._bounded(self.statuses, key, payload)

    def _feasibility_cb(self, message):
        payload = self._payload(message)
        if payload is None:
            return
        payload = copy.deepcopy(payload)
        payload["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            self.feasibility_history.append(payload)

    def _build(self):
        with self.lock:
            maps = copy.deepcopy(self.maps)
            statuses = copy.deepcopy(self.statuses)
            status_history = copy.deepcopy(self.status_history)
            feasibility = copy.deepcopy(self.feasibility_history)
        matched = sorted(set(maps).intersection(statuses))
        terminal = next((item for item in reversed(feasibility)
                         if item.get("state") in ("SELECTED", "REJECTED")), None)
        candidates = (terminal or {}).get("candidates", [])
        candidate_aerial_evidence = {
            item.get("id", "missing"): copy.deepcopy(item.get("aerial"))
            for item in candidates
        }
        return {
            "state": "RECORDED",
            "matched_pair_stamps_ns": matched,
            "matched_pair_count": len(matched),
            "maps": [maps[key] for key in sorted(maps)],
            "statuses": [statuses[key] for key in sorted(statuses)],
            "status_history": status_history,
            "terminal_feasibility": terminal,
            "candidate_aerial_evidence": candidate_aerial_evidence,
        }

    def write(self):
        self.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.output.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(self._build(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        os.replace(str(temporary), str(self.output))


def main():
    rospy.init_node("m5_step2_smoke_monitor")
    M5Step2SmokeMonitor()
    rospy.spin()


if __name__ == "__main__":
    main()
