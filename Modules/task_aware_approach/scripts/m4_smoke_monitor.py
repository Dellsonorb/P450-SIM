#!/usr/bin/env python3
"""Record M4 candidate identity and downstream no-goal safety evidence."""

import copy
import json
import os
import pathlib
import threading
import time

import rospy
from control_msgs.msg import FollowJointTrajectoryActionGoal
from geometry_msgs.msg import PoseStamped
from move_base_msgs.msg import MoveBaseActionGoal
from std_msgs.msg import String


class M4SmokeMonitor:
    def __init__(self):
        self.output = pathlib.Path(rospy.get_param("~output_file"))
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.feasibility_history = []
        self.source_key_relay_history = []
        self.approach_status_history = []
        self.approach_pose_history = []
        self.ground_status_history = []
        self.move_base_goals = []
        self.arm_goals = []
        self.subscribers = [
            rospy.Subscriber("/m4/task_feasibility", String,
                             self._feasibility_cb, queue_size=20),
            rospy.Subscriber("/m4/source_key_relay_status", String,
                             self._source_key_relay_cb, queue_size=20),
            rospy.Subscriber("/bunker/approach_status", String,
                             self._approach_status_cb, queue_size=50),
            rospy.Subscriber("/bunker/approach_pose", PoseStamped,
                             self._approach_pose_cb, queue_size=10),
            rospy.Subscriber("/ground_pick/status", String,
                             self._ground_status_cb, queue_size=50),
            rospy.Subscriber("/move_base/goal", MoveBaseActionGoal,
                             self._move_base_goal_cb, queue_size=20),
            rospy.Subscriber(
                "/arm_controller/follow_joint_trajectory/goal",
                FollowJointTrajectoryActionGoal, self._arm_goal_cb,
                queue_size=20),
        ]
        rospy.on_shutdown(self.write)

    @staticmethod
    def _payload(message):
        try:
            result = json.loads(message.data)
            return result if isinstance(result, dict) else None
        except (TypeError, ValueError):
            return None

    def _record(self, history, document):
        if document is None:
            return
        payload = copy.deepcopy(document)
        payload["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            history.append(payload)

    def _feasibility_cb(self, message):
        self._record(self.feasibility_history, self._payload(message))

    def _source_key_relay_cb(self, message):
        self._record(self.source_key_relay_history, self._payload(message))

    def _approach_status_cb(self, message):
        self._record(self.approach_status_history, self._payload(message))

    def _ground_status_cb(self, message):
        self._record(self.ground_status_history, self._payload(message))

    def _approach_pose_cb(self, message):
        orientation = message.pose.orientation
        self._record(self.approach_pose_history, {
            "frame_id": message.header.frame_id,
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "seq": int(message.header.seq),
            "position": [message.pose.position.x, message.pose.position.y,
                         message.pose.position.z],
            "orientation": [orientation.x, orientation.y,
                            orientation.z, orientation.w],
        })

    def _move_base_goal_cb(self, message):
        target = message.goal.target_pose
        orientation = target.pose.orientation
        self._record(self.move_base_goals, {
            "goal_id": message.goal_id.id,
            "frame_id": target.header.frame_id,
            "stamp_ns": int(target.header.stamp.to_nsec()),
            "position": [target.pose.position.x, target.pose.position.y,
                         target.pose.position.z],
            "orientation": [orientation.x, orientation.y,
                            orientation.z, orientation.w],
        })

    def _arm_goal_cb(self, message):
        trajectory = message.goal.trajectory
        self._record(self.arm_goals, {
            "goal_id": message.goal_id.id,
            "joint_names": list(trajectory.joint_names),
            "point_count": len(trajectory.points),
        })

    @staticmethod
    def _key(document):
        if not isinstance(document, dict):
            return None
        try:
            return (
                int(document["measurement_stamp_secs"]),
                int(document["measurement_stamp_nsecs"]),
                int(document["source_seq"]),
            )
        except (KeyError, TypeError, ValueError):
            return None

    def _build(self):
        with self.lock:
            feasibility = copy.deepcopy(self.feasibility_history)
            source_key_relay = copy.deepcopy(self.source_key_relay_history)
            approach = copy.deepcopy(self.approach_status_history)
            approach_poses = copy.deepcopy(self.approach_pose_history)
            ground = copy.deepcopy(self.ground_status_history)
            move_base_goals = copy.deepcopy(self.move_base_goals)
            arm_goals = copy.deepcopy(self.arm_goals)
        terminal = next((item for item in reversed(feasibility)
                         if item.get("state") in ("SELECTED", "REJECTED")), None)
        source_key = self._key(terminal)
        restored = next((item for item in reversed(source_key_relay)
                         if item.get("state") == "RESTORED"), None)
        relay_key_consistent = bool(
            source_key is not None and self._key(restored) == source_key)
        keyed_statuses = [item for item in approach if self._key(item) is not None]
        key_consistent = bool(
            relay_key_consistent and keyed_statuses and all(
                self._key(item) == source_key for item in keyed_statuses))
        reason = terminal.get("reason") if terminal else "MISSING"
        selected_candidate = (terminal or {}).get("selected_candidate")
        safe_reject = bool(
            terminal is not None and terminal.get("state") == "REJECTED" and
            reason == "NO_TASK_FEASIBLE_CANDIDATE" and
            not move_base_goals and not arm_goals)
        return {
            "state": "RECORDED",
            "terminal_feasibility": terminal,
            "selected_candidate": selected_candidate,
            "source_key": ({
                "measurement_stamp_secs": source_key[0],
                "measurement_stamp_nsecs": source_key[1],
                "source_seq": source_key[2],
            } if source_key is not None else None),
            "source_key_consistent": key_consistent,
            "relay_key_consistent": relay_key_consistent,
            "move_base_goal_count": len(move_base_goals),
            "arm_goal_count": len(arm_goals),
            "safe_reject": safe_reject,
            "safe_reject_reason": (
                "NO_TASK_FEASIBLE_CANDIDATE" if safe_reject else reason),
            "feasibility_history": feasibility,
            "source_key_relay_history": source_key_relay,
            "approach_status_history": approach,
            "approach_pose_history": approach_poses,
            "ground_status_history": ground,
            "move_base_goals": move_base_goals,
            "arm_goals": arm_goals,
        }

    def write(self):
        payload = self._build()
        self.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.output.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8")
        os.replace(str(temporary), str(self.output))


def main():
    rospy.init_node("m4_smoke_monitor")
    M4SmokeMonitor()
    rospy.spin()


if __name__ == "__main__":
    main()
