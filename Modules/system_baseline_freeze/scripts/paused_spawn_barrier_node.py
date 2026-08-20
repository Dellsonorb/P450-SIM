#!/usr/bin/env python3
"""Release Gazebo only after the Ground entity is safely initialized."""
import json
import math
import subprocess
import threading
import time

import rospy
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.srv import GetJointProperties, SetModelConfiguration
from std_msgs.msg import String
from std_srvs.srv import Empty

from system_baseline_freeze.startup_stow import (
    validate_initial_joint_positions)


class PausedSpawnBarrier:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name", "bunker_aubo")
        self.joint_names = list(rospy.get_param("~joint_names"))
        self.target = [float(value) for value in
                       rospy.get_param("~target_positions")]
        self.controllers = list(rospy.get_param(
            "~controllers", ["joint_state_controller", "arm_controller",
                             "gripper_controller"]))
        self.position_tolerance = float(rospy.get_param(
            "~position_tolerance", 0.02))
        self.timeout = float(rospy.get_param("~timeout", 20.0))
        self.step_timeout = float(rospy.get_param("~step_timeout", 3.0))
        self.gazebo_cli = rospy.get_param("~gazebo_cli", "/usr/bin/gz")
        self.status_topic = rospy.get_param(
            "~status_topic", "/baseline/simulation_start/status")
        values = self.target + [self.position_tolerance, self.timeout,
                                self.step_timeout]
        if (not self.model_name or not self.joint_names or
                len(self.joint_names) != len(set(self.joint_names)) or
                len(self.target) != len(self.joint_names) or
                not self.controllers or
                not all(math.isfinite(value) for value in values) or
                not self.gazebo_cli or self.position_tolerance <= 0.0 or
                self.timeout <= 0.0 or self.step_timeout <= 0.0):
            raise rospy.ROSInitException(
                "invalid paused spawn barrier parameters")
        self.expected = dict(zip(self.joint_names, self.target))
        self.paused_step_count = 0
        self.started = time.monotonic()
        self.publisher = rospy.Publisher(
            self.status_topic, String, queue_size=2, latch=True)
        self.pause = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
        self.unpause = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)
        self.get_joint = rospy.ServiceProxy(
            "/gazebo/get_joint_properties", GetJointProperties)
        self.set_configuration = rospy.ServiceProxy(
            "/gazebo/set_model_configuration", SetModelConfiguration)
        self.list_controllers = rospy.ServiceProxy(
            "/controller_manager/list_controllers", ListControllers)
        self.audit = {
            "state": "WAITING",
            "reason": "AWAITING_PAUSED_INITIAL_CONDITIONS",
            "physics_paused_during_initialization": True,
            "initialization_write_interfaces": [
                "gazebo_msgs/SetModelConfiguration before mission runtime",
                "one paused Gazebo world step to commit initial state"],
            "runtime_write_interfaces": [],
        }
        self._publish()

    def _publish(self, state=None, reason=None, **fields):
        if state is not None:
            self.audit["state"] = state
        if reason is not None:
            self.audit["reason"] = reason
        self.audit.update(fields)
        self.audit["ros_time"] = rospy.Time.now().to_sec()
        self.audit["wall_elapsed"] = time.monotonic() - self.started
        payload = json.dumps(self.audit, sort_keys=True)
        self.publisher.publish(String(data=payload))
        rospy.loginfo("[BASELINE_PAUSED_SPAWN] %s", payload)

    def _remaining(self, deadline):
        return max(0.1, deadline - time.monotonic())

    def _controller_states(self):
        return {item.name: item.state
                for item in self.list_controllers().controller}

    def _observed_positions(self):
        observed = {}
        for name in self.joint_names:
            response = self.get_joint("{}::{}".format(
                self.model_name, name))
            if not response.success or len(response.position) != 1:
                return None
            observed[name] = float(response.position[0])
        return observed

    def _step_paused_world(self):
        result = subprocess.run(
            [self.gazebo_cli, "world", "--step"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, timeout=self.step_timeout, check=False)
        if result.returncode != 0:
            raise RuntimeError(
                "PAUSED_WORLD_STEP_FAILED:{}".format(result.stderr.strip()))
        self.paused_step_count += 1

    def _controller_states_with_paused_steps(self, deadline):
        """Resolve controller switching without continuous physics."""
        last_states = {}
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            outcome = {}

            def query():
                try:
                    outcome["states"] = self._controller_states()
                except Exception as error:
                    outcome["error"] = error

            query_thread = threading.Thread(target=query)
            query_thread.daemon = True
            query_thread.start()
            while (query_thread.is_alive() and not rospy.is_shutdown() and
                   time.monotonic() < deadline):
                # switch_controller holds the controller-manager mutex until
                # an update.  Discrete paused steps satisfy that update without
                # exposing an uncontrolled continuously-running world.
                self._step_paused_world()
                query_thread.join(0.02)
            if query_thread.is_alive():
                raise RuntimeError("CONTROLLER_STATE_QUERY_TIMEOUT")
            if "error" in outcome:
                raise outcome["error"]
            last_states = outcome.get("states", {})
            if all(last_states.get(name) == "running"
                   for name in self.controllers):
                return last_states
            rospy.rostime.wallsleep(0.02)
        raise RuntimeError(
            "INITIALIZATION_TIMEOUT:CONTROLLERS_NOT_RUNNING:{}".format(
                last_states))

    def run(self):
        deadline = time.monotonic() + self.timeout
        last_observed = None
        try:
            for service in (
                    "/gazebo/pause_physics",
                    "/gazebo/unpause_physics",
                    "/gazebo/get_joint_properties",
                    "/gazebo/set_model_configuration",
                    "/controller_manager/list_controllers"):
                rospy.wait_for_service(
                    service, timeout=self._remaining(deadline))
            # Idempotent second pause closes the safety race even if the
            # orchestrator paused immediately before launching this process.
            self.pause()
            last_reason = "MODEL_JOINTS_PENDING"
            joint_audit = None
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                last_observed = self._observed_positions()
                if last_observed is not None:
                    break
                rospy.rostime.wallsleep(0.05)
            if last_observed is None:
                raise RuntimeError("INITIALIZATION_TIMEOUT:{}".format(
                    last_reason))

            response = self.set_configuration(
                self.model_name, "robot_description",
                self.joint_names, self.target)
            if not response.success:
                raise RuntimeError(
                    "INITIAL_CONFIGURATION_REJECTED:{}".format(
                        response.status_message))
            # Gazebo applies SetModelConfiguration in its update callback.
            # Advance exactly one iteration while the world stays paused;
            # this is an entity-initialization flush, not mission motion.
            self._step_paused_world()
            last_reason = "INITIAL_CONFIGURATION_NOT_COMMITTED"
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                observed = self._observed_positions()
                if observed is None:
                    last_reason = "JOINT_CONFIGURATION_UNAVAILABLE"
                    rospy.rostime.wallsleep(0.05)
                    continue
                last_observed = observed
                try:
                    joint_audit = validate_initial_joint_positions(
                        self.expected, observed, self.position_tolerance)
                except ValueError as error:
                    last_reason = str(error)
                    rospy.rostime.wallsleep(0.05)
                    continue
                break
            if joint_audit is None:
                raise RuntimeError(
                    "INITIALIZATION_TIMEOUT:{}".format(last_reason))

            # Start all controllers using discrete paused updates.  Continuous
            # physics is forbidden until both controller state and the joint
            # configuration immediately before release have been verified.
            states = self._controller_states_with_paused_steps(deadline)
            release_observed = self._observed_positions()
            if release_observed is None:
                raise RuntimeError("RELEASE_JOINT_CONFIGURATION_UNAVAILABLE")
            release_joint_audit = validate_initial_joint_positions(
                self.expected, release_observed, self.position_tolerance)
            self._publish(
                "RELEASING", "CONTROLLERS_STARTED_WHILE_PAUSED",
                controller_states=states,
                initial_joint_audit=joint_audit,
                controller_release_joint_audit=release_joint_audit,
                paused_step_count=self.paused_step_count)
            self.unpause()
            self._publish(
                "READY", "PHYSICS_RELEASED_AFTER_SAFE_INITIALIZATION",
                unpause_wall_time=time.time())
            return True
        except Exception as error:
            # Re-establish the fail-closed state even if failure happened
            # after the one permitted initialization release.
            paused_on_failure = False
            pause_error = ""
            try:
                self.pause()
                paused_on_failure = True
            except Exception as secondary_error:
                pause_error = str(secondary_error)
            self._publish(
                "FAILED", str(error),
                physics_paused_on_failure=paused_on_failure,
                pause_error=pause_error,
                expected_positions=self.expected,
                last_observed_positions=last_observed)
            return False


def main():
    rospy.init_node("baseline_paused_spawn_barrier")
    node = PausedSpawnBarrier()
    if not node.run():
        rospy.signal_shutdown("paused spawn initialization failed")
        return 2
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
