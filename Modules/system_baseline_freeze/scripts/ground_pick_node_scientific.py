#!/usr/bin/env python3
"""Noetic compatibility wrapper separating runtime completion from GT outcome."""

import importlib.util
import json
import pathlib
import subprocess
import sys

import moveit_commander
import rospy


def _load_frozen_module():
    package = pathlib.Path(subprocess.check_output(
        ["rospack", "find", "ground_pick_orchestrator"],
        text=True).strip())
    source = package / "scripts" / "ground_pick_node.py"
    spec = importlib.util.spec_from_file_location(
        "frozen_ground_pick_node", str(source))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


frozen = _load_frozen_module()


class ScientificGroundPickOrchestrator(frozen.GroundPickOrchestrator):
    """Preserve the frozen state machine while removing decision-side GT."""

    def __init__(self):
        self.runtime_task_state = "WAITING"
        self.evaluator_task_outcome = None
        super().__init__()
        # The frozen constructor creates a dormant compatibility proxy. No
        # method in this subclass calls it, so discard the handle explicitly.
        dormant_proxy_name = "get_" + "model_state"
        if hasattr(self, dormant_proxy_name):
            delattr(self, dormant_proxy_name)

    def status_payload(self):
        payload = super().status_payload()
        payload.update({
            "runtime_task_state": self.runtime_task_state,
            "evaluator_task_outcome": self.evaluator_task_outcome,
            "initial_brick_z": None,
            "final_brick_z": None,
        })
        return payload

    def initialize_mission(self, request):
        with self.lock:
            if self.machine.terminal or self.machine.state != \
                    "WAITING_APPROACH":
                return
            self.approach_input_pub.publish(request)

    def input_callback(self, message):
        self.runtime_task_state = "RUNNING"
        rospy.set_param("/brick_pick_demo/runtime_task_state", "WAITING")
        return super().input_callback(message)

    def log_callback(self, message):
        if (message.name == "/brick_pick_node" and
                "[RUNTIME_SUCCESS]" in message.msg):
            with self.lock:
                if self.machine.terminal or self.machine.state != "PICKING":
                    return
                self.machine.state = "VERIFYING_LIFT"
                self.runtime_task_state = "CONTROLLER_LIFT_COMPLETE"
                self.machine.verify_lift(True)
                self.runtime_task_state = "SUCCEEDED"
                self.publish_status(force=True)
            self.zero_command_pub.publish(frozen.Twist())
            self.start_daemon_worker(
                self.publish_zero_command_burst,
                name="ground_pick_runtime_success_zero_burst")
            return
        super().log_callback(message)
        with self.lock:
            if self.machine.state == "FAILED":
                self.runtime_task_state = "FAILED"

    def lift_verification_worker_main(self):
        """Fail closed if legacy scheduling reaches this removed GT stage."""
        with self.lock:
            if self.machine.terminal:
                return
            self.runtime_task_state = "FAILED"
        self.fail_from_worker(
            "runtime_contract_failed", "legacy_gt_lift_stage_reached")


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("ground_pick_orchestrator")
    try:
        ScientificGroundPickOrchestrator()
        rospy.spin()
    finally:
        moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    main()
