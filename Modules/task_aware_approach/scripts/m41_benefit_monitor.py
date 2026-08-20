#!/usr/bin/env python3
"""Audit candidate decisions and downstream stages for one M4.1 trial."""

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


class M41BenefitMonitor:
    def __init__(self):
        self.output = pathlib.Path(rospy.get_param("~output_file"))
        self.approach_mode = rospy.get_param("~approach_mode")
        if self.approach_mode not in ("pose_only", "task_aware"):
            raise ValueError("approach_mode must be pose_only or task_aware")
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.feasibility_history = []
        self.approach_status_history = []
        self.approach_pose_history = []
        self.ground_status_history = []
        self.move_base_goals = []
        self.arm_goals = []
        self.subscribers = [
            rospy.Subscriber("/m4/task_feasibility", String,
                             self._feasibility_cb, queue_size=30),
            rospy.Subscriber("/bunker/approach_status", String,
                             self._approach_status_cb, queue_size=60),
            rospy.Subscriber("/bunker/approach_pose", PoseStamped,
                             self._approach_pose_cb, queue_size=10),
            rospy.Subscriber("/ground_pick/status", String,
                             self._ground_status_cb, queue_size=60),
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
            payload = json.loads(message.data)
            return payload if isinstance(payload, dict) else None
        except (TypeError, ValueError):
            return None

    def _record(self, history, payload):
        if payload is None:
            return
        document = copy.deepcopy(payload)
        document["monitor_wall_elapsed"] = time.monotonic() - self.started
        with self.lock:
            history.append(document)

    def _feasibility_cb(self, message):
        self._record(self.feasibility_history, self._payload(message))

    def _approach_status_cb(self, message):
        self._record(self.approach_status_history, self._payload(message))

    def _ground_status_cb(self, message):
        self._record(self.ground_status_history, self._payload(message))

    @staticmethod
    def _pose_document(message):
        orientation = message.pose.orientation
        return {
            "frame_id": message.header.frame_id,
            "stamp_ns": int(message.header.stamp.to_nsec()),
            "seq": int(message.header.seq),
            "position": [message.pose.position.x, message.pose.position.y,
                         message.pose.position.z],
            "orientation": [orientation.x, orientation.y,
                            orientation.z, orientation.w],
        }

    def _approach_pose_cb(self, message):
        self._record(self.approach_pose_history,
                     self._pose_document(message))

    def _move_base_goal_cb(self, message):
        document = self._pose_document(message.goal.target_pose)
        document["goal_id"] = message.goal_id.id
        self._record(self.move_base_goals, document)

    def _arm_goal_cb(self, message):
        trajectory = message.goal.trajectory
        self._record(self.arm_goals, {
            "goal_id": message.goal_id.id,
            "joint_names": list(trajectory.joint_names),
            "point_count": len(trajectory.points),
        })

    def _task_aware_decision(self, feasibility):
        terminal = next((item for item in reversed(feasibility)
                         if item.get("state") in ("SELECTED", "REJECTED")),
                        None)
        selected = (terminal or {}).get("selected_candidate")
        candidates = (terminal or {}).get("candidates", [])
        rejected = [{
            "id": item.get("id"),
            "reasons": list(item.get("rejection_reasons", [])),
            "score_components": item.get("score_components"),
        } for item in candidates if item.get("feasible") is not True]
        safe_reject = bool(
            terminal and terminal.get("state") == "REJECTED" and
            terminal.get("reason") == "NO_TASK_FEASIBLE_CANDIDATE")
        return terminal, selected, rejected, safe_reject

    @staticmethod
    def _pose_only_decision(statuses, poses):
        terminal = next((item for item in reversed(statuses)
                         if item.get("state") in
                         ("ARRIVED", "NAVIGATION_FAILED", "REJECTED")), None)
        generated = next((item for item in statuses
                          if item.get("state") == "APPROACH_GENERATED"), None)
        selected = None
        if generated is not None:
            selected = {
                "id": generated.get("candidate_id"),
                "score": generated.get("score"),
                "score_components": {
                    "plan_length": generated.get("plan_length"),
                    "frozen_pose_only_score": generated.get("score"),
                },
                "pose": poses[0] if poses else None,
            }
        decision = generated or terminal
        rejected = copy.deepcopy((decision or {}).get(
            "rejected_candidates", []))
        safe_reject = bool(
            terminal and terminal.get("state") == "REJECTED" and
            terminal.get("reason") == "NO_SAFE_CANDIDATE")
        return terminal, selected, rejected, safe_reject

    def _build(self):
        with self.lock:
            feasibility = copy.deepcopy(self.feasibility_history)
            statuses = copy.deepcopy(self.approach_status_history)
            poses = copy.deepcopy(self.approach_pose_history)
            ground = copy.deepcopy(self.ground_status_history)
            move_goals = copy.deepcopy(self.move_base_goals)
            arm_goals = copy.deepcopy(self.arm_goals)
        if self.approach_mode == "task_aware":
            terminal, selected, rejections, safe_reject = \
                self._task_aware_decision(feasibility)
        else:
            terminal, selected, rejections, safe_reject = \
                self._pose_only_decision(statuses, poses)
        terminal_ground = next((item for item in reversed(ground)
                                if item.get("state") in
                                ("SUCCEEDED", "FAILED")), None) or {}
        initial_z = terminal_ground.get("initial_brick_z")
        final_z = terminal_ground.get("final_brick_z")
        brick_lift = (float(final_z) - float(initial_z)
                      if initial_z is not None and final_z is not None
                      else None)
        safe_reject = bool(
            safe_reject and not poses and not move_goals and not arm_goals)
        return {
            "state": "RECORDED",
            "approach_mode": self.approach_mode,
            "terminal_approach": terminal,
            "selected_candidate": selected,
            "candidate_rejections": rejections,
            "safe_reject": safe_reject,
            "navigation_success": bool(
                terminal_ground.get("navigation_success")),
            "refine_success": bool(
                terminal_ground.get("perception_success")),
            "planning_success": bool(
                terminal_ground.get("planning_success")),
            "grasp_success": bool(terminal_ground.get("grasp_success")),
            "end_to_end_success": bool(
                terminal_ground.get("end_to_end_success")),
            "brick_lift": brick_lift,
            "approach_pose_count": len(poses),
            "move_base_goal_count": len(move_goals),
            "arm_goal_count": len(arm_goals),
            "feasibility_history": feasibility,
            "approach_status_history": statuses,
            "approach_pose_history": poses,
            "ground_status_history": ground,
            "move_base_goals": move_goals,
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
    rospy.init_node("m41_benefit_monitor")
    M41BenefitMonitor()
    rospy.spin()


if __name__ == "__main__":
    main()
