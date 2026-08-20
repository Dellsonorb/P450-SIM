#!/usr/bin/env python3
"""Run one fair M3 trial while treating frozen stacks as black boxes."""

import copy
import json
import math
import os
import pathlib
import signal
import subprocess
import threading
import time

import rospy
import rosnode
import rosservice
import tf2_ros
import yaml
from gazebo_msgs.srv import DeleteModel, GetModelState, SpawnModel
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from prometheus_msgs.msg import UAVState
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from ground_aerial_benchmark.runtime_scenarios import (
    canonical_runtime_scenario_hash,
    load_runtime_scenario,
)
from ground_aerial_benchmark.runtime_quiescence import (
    remaining_search_runtime,
)
from ground_aerial_benchmark.source_gate import (
    SourceGate,
    SourceGateError,
    SourceMeasurement,
)


def _yaw(orientation):
    return euler_from_quaternion((orientation.x, orientation.y,
                                  orientation.z, orientation.w))[2]


def _normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw_error_pi(first, second):
    difference = abs(_normalize(float(first) - float(second)))
    return min(difference, abs(math.pi - difference))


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
        "yaw": _yaw(orientation),
    }


def _key(message):
    return (int(message.header.stamp.secs), int(message.header.stamp.nsecs),
            int(message.header.seq))


def _key_document(key):
    if key is None:
        return None
    return {"secs": key[0], "nsecs": key[1], "seq": key[2]}


class M3TrialOrchestrator(object):
    """Own process sequencing and measurement release, never algorithms."""

    def __init__(self):
        self.strategy = rospy.get_param("~strategy")
        if self.strategy not in ("ground", "aerial"):
            raise ValueError("strategy must be ground or aerial")
        self.scenario_file = rospy.get_param("~scenario_file")
        self.aerial_scenario_file = rospy.get_param("~aerial_scenario_file")
        self.viewpoint_file = rospy.get_param("~viewpoint_file")
        self.result_file = pathlib.Path(rospy.get_param("~result_file"))
        self.provenance_file = pathlib.Path(rospy.get_param("~provenance_file"))
        self.downstream_mode = rospy.get_param(
            "~downstream_mode", "pose_only")
        downstream_profiles = {
            "pose_only": (
                "ground_aerial_benchmark", "shared_ground_downstream.launch"),
            "task_aware": (
                "task_aware_approach", "m4_ground_downstream.launch"),
        }
        if self.downstream_mode not in downstream_profiles:
            raise ValueError("downstream_mode must be pose_only or task_aware")
        self.downstream_package, self.downstream_launch = \
            downstream_profiles[self.downstream_mode]
        self.timeouts = yaml.safe_load(open(
            rospy.get_param("~timeout_file"), encoding="utf-8"))
        self.scenario = load_runtime_scenario(self.scenario_file)
        self.scenario_hash = canonical_runtime_scenario_hash(self.scenario)
        self.traversal_sdf_file = pathlib.Path(
            self.scenario_file).with_name("traversal-obstacle.sdf")
        self.provenance = json.loads(self.provenance_file.read_text(encoding="utf-8"))

        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.source_started = None
        self.source_finished = None
        self.downstream_started = None
        self.source_gate = SourceGate(self.strategy)
        self.children = {}
        self.cleaned = False
        self.infrastructure_complete = False
        self.infrastructure_failure = ""
        self.failure_stage = ""
        self.phase_history = []
        self.timings = {}

        self.raw_ground_pose = None
        self.raw_aerial_pose = None
        self.ground_status = None
        self.bridge_status = None
        self.forwarded_bridge_status = None
        self.bridge_status_history = []
        self.bridge_poses_by_key = {}
        self.bridge_status_by_key = {}
        self.relay_status = None
        self.preflight_status = None
        self.viewpoint_state = ""
        self.ground_task_status = None
        self.approach_pose = None
        self.approach_status = None
        self.source_key_relay_status = None
        self.refined_pose = None
        self.official_pose = None
        self.latest_odom = None
        self.latest_twist = None
        self.latest_cmd = None
        self.uav_state = None
        self.p450_ever_armed = False
        self.p450_path = []
        self.p450_flight_distance = 0.0
        self.p450_flight_time = 0.0
        self.p450_flight_started = None
        self.p450_flight_finished = None
        self.initial_models = {}
        self.final_models = {}
        self.forwarded_pose = None
        self.forwarded_key = None
        self.forwarded_count = 0
        self.ignored_count = 0
        self.landing_audit = {}
        self.runtime_teardown_remaining = []
        self.latest_costmap = None
        self.latest_costmap_received = None
        self.traversal_spawned_wall = None
        self.traversal_obstacle_audit = {"required": False}
        occlusion_models = [item.model for item in
                            getattr(self.scenario, "obstacles", ())
                            if item.role == "occlusion"]
        self.occlusion_removed_wall = None
        self.occlusion_obstacle_audit = {
            "required": bool(occlusion_models),
            "models": occlusion_models,
            "removed": False,
            "costmap_cleared": False,
        }
        self.get_model = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        self.delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        self.spawn_model = rospy.ServiceProxy(
            "/gazebo/spawn_sdf_model", SpawnModel)
        self.abort_mission = rospy.ServiceProxy(
            "/m1_aerial_viewpoint_mission/abort", Trigger)
        self.clear_costmaps = rospy.ServiceProxy(
            "/move_base/clear_costmaps", Empty)
        self.coarse_pub = rospy.Publisher(
            "/m3/coarse_pose", PoseStamped, queue_size=1, latch=False)
        self.zero_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=2)
        self.phase_pub = rospy.Publisher(
            "/m3/benchmark/phase", String, queue_size=10, latch=True)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(180.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self._subscribe()
        rospy.on_shutdown(self._cleanup)

    def _subscribe(self):
        subscriptions = (
            ("/m3/raw_ground_coarse", PoseStamped, self._ground_pose_cb),
            ("/m3/raw_aerial_coarse", PoseStamped, self._aerial_pose_cb),
            ("/ground_pick/known_brick_pose", PoseStamped,
             self._bridge_pose_cb),
            ("/ground_pick/initial_discovery_status", String,
             self._ground_discovery_cb),
            ("/ground_pick/aerial_bridge/status", String, self._bridge_cb),
            ("/m2/one_shot_relay/status", String, self._relay_cb),
            ("/m2/shared_world_preflight/status", String, self._preflight_cb),
            ("/m1/viewpoint_state", String, self._viewpoint_cb),
            ("/ground_pick/status", String, self._ground_task_cb),
            ("/bunker/approach_pose", PoseStamped, self._approach_pose_cb),
            ("/bunker/approach_status", String, self._approach_status_cb),
            ("/m4/source_key_relay_status", String,
             self._source_key_relay_status_cb),
            ("/ground_pick/refined_brick_pose", PoseStamped, self._refined_cb),
            ("/brick_pose", PoseStamped, self._official_cb),
            ("/odom", Odometry, self._odom_cb),
            ("/move_base/global_costmap/costmap", OccupancyGrid,
             self._costmap_cb),
            ("/cmd_vel", Twist, self._cmd_cb),
            ("/uav1/prometheus/state", UAVState, self._uav_cb),
        )
        self.subscribers = [rospy.Subscriber(
            topic, kind, callback, queue_size=20)
            for topic, kind, callback in subscriptions]

    @staticmethod
    def _json(message):
        try:
            payload = json.loads(message.data)
            return payload if isinstance(payload, dict) else None
        except (TypeError, ValueError):
            return None

    def _ground_pose_cb(self, message):
        with self.lock:
            self.raw_ground_pose = copy.deepcopy(message)

    def _aerial_pose_cb(self, message):
        with self.lock:
            self.raw_aerial_pose = copy.deepcopy(message)

    @staticmethod
    def _bounded_cache(cache, key, value, maximum=256):
        cache[key] = value
        while len(cache) > maximum:
            del cache[next(iter(cache))]

    def _bridge_pose_cb(self, message):
        with self.lock:
            self._bounded_cache(
                self.bridge_poses_by_key, _key(message),
                copy.deepcopy(message))

    def _ground_discovery_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.ground_status = payload

    def _bridge_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.bridge_status = payload
                self.bridge_status_history.append(payload)
                if len(self.bridge_status_history) > 64:
                    del self.bridge_status_history[0]
                if payload.get("state") == "PUBLISHED":
                    try:
                        key = (int(payload["measurement_stamp_secs"]),
                               int(payload["measurement_stamp_nsecs"]),
                               int(payload["source_seq"]))
                    except (KeyError, TypeError, ValueError):
                        return
                    self._bounded_cache(
                        self.bridge_status_by_key, key,
                        copy.deepcopy(payload))

    def _relay_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.relay_status = payload

    def _preflight_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.preflight_status = payload

    def _viewpoint_cb(self, message):
        with self.lock:
            self.viewpoint_state = message.data

    def _ground_task_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.ground_task_status = payload

    def _approach_pose_cb(self, message):
        with self.lock:
            self.approach_pose = copy.deepcopy(message)

    def _approach_status_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.approach_status = payload

    def _source_key_relay_status_cb(self, message):
        payload = self._json(message)
        if payload is not None:
            with self.lock:
                self.source_key_relay_status = payload

    def _refined_cb(self, message):
        with self.lock:
            self.refined_pose = copy.deepcopy(message)

    def _official_cb(self, message):
        with self.lock:
            self.official_pose = copy.deepcopy(message)

    def _odom_cb(self, message):
        with self.lock:
            self.latest_odom = (message.pose.pose.position.x,
                                message.pose.pose.position.y,
                                _yaw(message.pose.pose.orientation))
            self.latest_twist = (message.twist.twist.linear.x,
                                 message.twist.twist.angular.z)

    def _costmap_cb(self, message):
        with self.lock:
            self.latest_costmap = copy.deepcopy(message)
            self.latest_costmap_received = time.monotonic()

    def _cmd_cb(self, message):
        with self.lock:
            self.latest_cmd = (message.linear.x, message.angular.z)

    def _uav_cb(self, message):
        with self.lock:
            self.uav_state = message
            if message.armed:
                self.p450_ever_armed = True
                if self.p450_flight_started is None:
                    self.p450_flight_started = time.monotonic()
            elif self.p450_ever_armed and self.p450_flight_finished is None:
                self.p450_flight_finished = time.monotonic()

    def _elapsed(self):
        return time.monotonic() - self.started

    def _phase(self, state, reason=""):
        payload = {"state": state, "reason": reason,
                   "strategy": self.strategy,
                   "scenario_id": self.scenario.scenario_id,
                   "wall_elapsed": self._elapsed()}
        self.phase_history.append(payload)
        self.phase_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        rospy.loginfo("[M3_PHASE] %s", json.dumps(payload, sort_keys=True))

    def _start_child(self, name, launch_file, arguments=None, package=None):
        if name in self.children:
            raise RuntimeError("child already exists: " + name)
        command = ["roslaunch", package or "ground_aerial_benchmark", launch_file]
        command.extend(arguments or [])
        process = subprocess.Popen(command, start_new_session=True)
        self.children[name] = process
        return process

    def _stop_child(self, name):
        process = self.children.pop(name, None)
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGINT)
            process.wait(timeout=12.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            if process.poll() is None:
                os.killpg(os.getpgid(process.pid), signal.SIGKILL)
                process.wait(timeout=5.0)

    def _children_healthy(self):
        return all(process.poll() is None for process in self.children.values())

    def _wait(self, predicate, timeout, stage):
        deadline = time.monotonic() + float(timeout)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if predicate():
                return True
            if not self._children_healthy():
                raise RuntimeError("{} child exited".format(stage))
            self._sample_p450_path()
            rospy.rostime.wallsleep(0.05)
        raise RuntimeError("{} timeout".format(stage))

    def _model_state(self, name):
        try:
            response = self.get_model(name, "world")
        except rospy.ServiceException:
            return None
        if not response.success:
            return None
        return {
            "position": [response.pose.position.x, response.pose.position.y,
                         response.pose.position.z],
            "yaw": _yaw(response.pose.orientation),
            "linear_speed": math.sqrt(
                response.twist.linear.x ** 2 + response.twist.linear.y ** 2 +
                response.twist.linear.z ** 2),
            "angular_speed": math.sqrt(
                response.twist.angular.x ** 2 + response.twist.angular.y ** 2 +
                response.twist.angular.z ** 2),
        }

    def _sample_p450_path(self):
        if self.strategy != "aerial":
            return
        pose = self._model_state("p450_D435i_0")
        if pose is None:
            return
        point = tuple(pose["position"])
        if self.p450_path:
            self.p450_flight_distance += math.sqrt(sum(
                (point[index] - self.p450_path[-1][index]) ** 2
                for index in range(3)))
        self.p450_path.append(point)

    def _capture_initial_models(self):
        self.initial_models = {
            name: self._model_state(name)
            for name in ("brick", "bunker_aubo", "p450_D435i_0")
        }

    def _source_measurement(self, pose, terminal_status):
        orientation = pose.pose.orientation
        return SourceMeasurement(
            strategy=self.strategy, key=_key(pose),
            frame_id=pose.header.frame_id,
            position=(pose.pose.position.x, pose.pose.position.y,
                      pose.pose.position.z),
            quaternion=(orientation.x, orientation.y,
                        orientation.z, orientation.w),
            terminal_status=terminal_status)

    def _relay_forwarded_key(self):
        relay = self.relay_status or {}
        relay_key = relay.get("forwarded_source_key", {})
        def values(document):
            return (int(document.get("secs", -1)),
                    int(document.get("nsecs", -1)),
                    int(document.get("seq", -1)))
        key = values(relay_key)
        return key if relay.get("forwarded_count", 0) == 1 and \
            min(key) >= 0 else None

    def _relay_key_matches(self, pose):
        key = _key(pose)
        bridge = self.bridge_status_by_key.get(key, {})
        return bool(self._relay_forwarded_key() == key and
                    bridge.get("state") == "PUBLISHED")

    def _accepted_aerial_pose(self):
        with self.lock:
            key = self._relay_forwarded_key()
            if key is None or key not in self.bridge_status_by_key:
                return None
            pose = self.raw_aerial_pose
            if pose is None or _key(pose) != key:
                pose = self.bridge_poses_by_key.get(key)
            if pose is None or not self._relay_key_matches(pose):
                return None
            return (copy.deepcopy(pose),
                    copy.deepcopy(self.bridge_status_by_key[key]))

    def _delete_search_model(self):
        rospy.wait_for_service("/gazebo/delete_model", timeout=10.0)
        response = self.delete_model("bunker_aubo")
        if not response.success:
            raise RuntimeError("failed to delete fixed search model: " +
                               response.status_message)
        self._wait(lambda: self._model_state("bunker_aubo") is None,
                   10.0, "delete_search_model")

    @staticmethod
    def _ros_nodes():
        try:
            return rosnode.get_node_names()
        except rosnode.ROSNodeIOException:
            return []

    @staticmethod
    def _ros_services():
        try:
            return rosservice.get_service_list()
        except rosservice.ROSServiceIOException:
            return []

    def _search_runtime_remaining(self):
        self.runtime_teardown_remaining = remaining_search_runtime(
            self._model_state("bunker_aubo") is not None,
            self._ros_nodes(), self._ros_services())
        return self.runtime_teardown_remaining

    def _wait_search_runtime_quiescent(self):
        try:
            self._wait(lambda: not self._search_runtime_remaining(),
                       self.timeouts["runtime_teardown"],
                       "search_runtime_teardown")
        except RuntimeError as error:
            raise RuntimeError("{}: {}".format(
                error, ",".join(self.runtime_teardown_remaining)))

    def _traversal_obstacle(self):
        return next((item for item in getattr(self.scenario, "obstacles", ())
                     if item.role == "traversal"), None)

    def _occlusion_obstacles(self):
        return tuple(item for item in
                     getattr(self.scenario, "obstacles", ())
                     if item.role == "occlusion")

    def _remove_occlusion_obstacles(self):
        obstacles = self._occlusion_obstacles()
        if not obstacles:
            return
        rospy.wait_for_service("/gazebo/delete_model", timeout=10.0)
        initial_states = {}
        for obstacle in obstacles:
            initial_states[obstacle.model] = self._model_state(obstacle.model)
            if initial_states[obstacle.model] is None:
                raise RuntimeError(
                    "occlusion obstacle missing before removal: " +
                    obstacle.model)
            response = self.delete_model(obstacle.model)
            if not response.success:
                raise RuntimeError("occlusion obstacle removal failed: " +
                                   response.status_message)
        self.occlusion_removed_wall = time.monotonic()
        self._wait(lambda: all(self._model_state(item.model) is None
                               for item in obstacles),
                   10.0, "occlusion_model_removal")
        self.occlusion_obstacle_audit.update({
            "initial_model_states": initial_states,
            "removed": True,
            "removed_after_source_seconds": (
                self.occlusion_removed_wall - self.source_finished),
        })

    def _spawn_traversal_obstacle(self):
        obstacle = self._traversal_obstacle()
        if obstacle is None:
            self.traversal_obstacle_audit = {"required": False}
            return
        if self._model_state(obstacle.model) is not None:
            raise RuntimeError("traversal obstacle already exists")
        model_xml = self.traversal_sdf_file.read_text(encoding="utf-8")
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = obstacle.pose[:3]
        quaternion = quaternion_from_euler(0.0, 0.0, obstacle.pose[3])
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = quaternion
        rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=10.0)
        response = self.spawn_model(
            obstacle.model, model_xml, "", pose, "world")
        if not response.success:
            raise RuntimeError("traversal obstacle spawn failed: " +
                               response.status_message)
        self.traversal_spawned_wall = time.monotonic()
        self._wait(lambda: self._model_state(obstacle.model) is not None,
                   10.0, "traversal_model_ready")
        self.traversal_obstacle_audit = {
            "required": True,
            "model": obstacle.model,
            "expected_pose": list(obstacle.pose),
            "expected_size": list(obstacle.size),
            "model_state": self._model_state(obstacle.model),
            "spawned_after_source_seconds": (
                self.traversal_spawned_wall - self.source_finished),
            "costmap_observed": False,
        }

    def _costmap_contains(self, obstacle, after_wall):
        with self.lock:
            grid = self.latest_costmap
            received = self.latest_costmap_received
        if (grid is None or received is None or
                received <= after_wall or
                grid.header.frame_id not in ("map", "odom")):
            return False
        resolution = grid.info.resolution
        width = grid.info.width
        height = grid.info.height
        origin = grid.info.origin.position
        cosine = math.cos(-obstacle.pose[3])
        sine = math.sin(-obstacle.pose[3])
        for row in range(height):
            y = origin.y + (row + 0.5) * resolution
            for column in range(width):
                value = grid.data[row * width + column]
                if value < 50:
                    continue
                x = origin.x + (column + 0.5) * resolution
                dx = x - obstacle.pose[0]
                dy = y - obstacle.pose[1]
                local_x = cosine * dx - sine * dy
                local_y = sine * dx + cosine * dy
                if (abs(local_x) <= obstacle.size[0] * 0.5 + resolution and
                        abs(local_y) <= obstacle.size[1] * 0.5 + resolution):
                    return True
        return False

    def _costmap_contains_obstacle(self):
        obstacle = self._traversal_obstacle()
        return (True if obstacle is None else
                self._costmap_contains(obstacle,
                                       self.traversal_spawned_wall))

    def _wait_occlusion_costmap_clear(self):
        obstacles = self._occlusion_obstacles()
        if not obstacles:
            return
        rospy.wait_for_message("/scan", LaserScan, timeout=5.0)
        rospy.wait_for_service("/move_base/clear_costmaps", timeout=5.0)
        self.clear_costmaps()
        cleared_wall = time.monotonic()
        self.occlusion_obstacle_audit.update({
            "clear_costmaps_called": True,
            "clear_costmaps_wall_elapsed": self._elapsed(),
        })
        self._wait(
            lambda: all(not self._costmap_contains(
                item, cleared_wall) for item in obstacles),
            12.0, "occlusion_costmap_clear")
        self.occlusion_obstacle_audit["costmap_cleared"] = True
        self.occlusion_obstacle_audit["costmap_frame"] = \
            self.latest_costmap.header.frame_id
        self._phase("OCCLUSION_CLEARED")

    def _wait_traversal_costmap(self):
        if self._traversal_obstacle() is None:
            return
        rospy.wait_for_message("/scan", LaserScan, timeout=5.0)
        self._wait(self._costmap_contains_obstacle, 12.0,
                   "traversal_costmap_observation")
        self.traversal_obstacle_audit["costmap_observed"] = True
        self.traversal_obstacle_audit["costmap_frame"] = \
            self.latest_costmap.header.frame_id
        self._phase("TRAVERSAL_READY")

    def _start_downstream(self):
        self.downstream_started = time.monotonic()
        self._start_child(
            "downstream", self.downstream_launch,
            package=self.downstream_package)
        ready_timeout = self.timeouts["downstream_ready"]
        # Gazebo can spawn the model before the first /clock sample reaches
        # newly launched nodes.  Releasing a pose in that window makes the
        # frozen Approach node construct an already-expired ROS-time deadline.
        self._wait(lambda: rospy.Time.now().to_sec() > 0.0,
                   ready_timeout, "downstream_clock")
        self._wait(lambda: self._model_state("bunker_aubo") is not None,
                   ready_timeout, "downstream_ready")
        # The common orchestrator advertises a latched IDLE status only after
        # its frozen Approach/Navigation/Refine/Pick stack is subscribed.
        self._wait(lambda: (self.ground_task_status or {}).get("state") == "IDLE",
                   ready_timeout, "ground_task_ready")
        if self.downstream_mode == "task_aware":
            # /m3/coarse_pose is deliberately non-latched.  Both M4 consumers
            # must advertise readiness before this one-shot measurement is
            # released, otherwise the exact source-key chain cannot be built.
            self._wait(
                lambda: (self.source_key_relay_status or {}).get("state") ==
                "READY", ready_timeout, "source_key_relay_ready")
            self._wait(
                lambda: (self.approach_status or {}).get("state") == "READY",
                ready_timeout, "task_aware_approach_ready")
        rospy.wait_for_service("/move_base/make_plan", timeout=ready_timeout)
        rospy.wait_for_message(
            "/move_base/global_costmap/costmap", OccupancyGrid,
            timeout=ready_timeout)

    def _publish_coarse_once(self):
        if self.forwarded_pose is None or self.forwarded_count != 0:
            raise RuntimeError("coarse pose cannot be released")
        deadline = time.monotonic() + 8.0
        expected_connections = 2 if self.downstream_mode == "task_aware" else 1
        while self.coarse_pub.get_num_connections() < expected_connections:
            if time.monotonic() >= deadline:
                raise RuntimeError("coarse subscriber unavailable")
            rospy.rostime.wallsleep(0.05)
        self.coarse_pub.publish(copy.deepcopy(self.forwarded_pose))
        self.forwarded_count = 1
        self.timings["coarse_released"] = self._elapsed()
        self._phase("COARSE_RELEASED")

    def _run_ground_source(self):
        self.source_started = time.monotonic()
        self._phase("GROUND_DISCOVERY")
        self._start_child("source", "ground_discovery_phase.launch", [
            "scenario_id:=" + self.scenario.scenario_id])
        self._wait(lambda: (self.ground_status or {}).get("state") in
                   ("FOUND", "REJECTED"), self.timeouts["ground_discovery"],
                   "ground_discovery")
        if self.ground_status.get("state") == "REJECTED":
            self.source_gate.reject(self.ground_status.get("detail", "REJECTED"))
            self.failure_stage = "initial_detection"
            self._phase("SCIENTIFIC_REJECTION", self.source_gate.reason)
            return False
        self._wait(lambda: self.raw_ground_pose is not None, 2.0,
                   "ground_pose_after_found")
        event = self.source_gate.offer(self._source_measurement(
            self.raw_ground_pose, "FOUND"))
        if event.state != "FORWARDED":
            raise RuntimeError("Ground source was not forwarded")
        self.forwarded_pose = copy.deepcopy(self.raw_ground_pose)
        self.forwarded_key = _key(self.forwarded_pose)
        self.source_finished = time.monotonic()
        self._stop_child("source")
        self._delete_search_model()
        self._wait_search_runtime_quiescent()
        self._remove_occlusion_obstacles()
        self._spawn_traversal_obstacle()
        self._start_downstream()
        self._wait_occlusion_costmap_clear()
        self._wait_traversal_costmap()
        self._publish_coarse_once()
        return True

    def _abort_and_land_p450(self):
        rospy.wait_for_service("/m1_aerial_viewpoint_mission/abort", timeout=5.0)
        response = self.abort_mission()
        self.landing_audit["abort_success"] = bool(response.success)
        self.landing_audit["abort_message"] = response.message
        stable_since = [None]
        def landed():
            model = self._model_state("p450_D435i_0")
            state_safe = self.uav_state is not None and not self.uav_state.armed
            model_safe = bool(model is not None and model["position"][2] <= 0.32
                              and model["linear_speed"] <= 0.10)
            if state_safe and model_safe:
                stable_since[0] = stable_since[0] or time.monotonic()
                return time.monotonic() - stable_since[0] >= 1.0
            stable_since[0] = None
            return False
        self._wait(landed, self.timeouts["p450_landing"], "p450_landing")
        self.p450_flight_finished = self.p450_flight_finished or time.monotonic()
        self.p450_flight_time = max(
            0.0, self.p450_flight_finished -
            (self.p450_flight_started or self.source_started))
        self.landing_audit["landed_model"] = self._model_state("p450_D435i_0")
        self.landing_audit["ever_armed"] = self.p450_ever_armed

    def _run_aerial_source(self):
        self._start_downstream()
        self.source_started = time.monotonic()
        self._phase("AERIAL_PERCEPTION")
        args = [
            "scenario_file:=" + self.aerial_scenario_file,
            "viewpoint_file:=" + self.viewpoint_file,
            "p450_initial_x:={}".format(self.scenario.p450_initial[0]),
            "p450_initial_y:={}".format(self.scenario.p450_initial[1]),
            "p450_initial_z:={}".format(self.scenario.p450_initial[2]),
            "p450_initial_yaw:={}".format(self.scenario.p450_initial[3]),
        ]
        self._start_child("source", "aerial_source.launch", args)
        accepted = [None]
        def accepted_pair():
            accepted[0] = self._accepted_aerial_pose()
            return accepted[0] is not None
        self._wait(accepted_pair,
                   self.timeouts["aerial_acquisition"], "aerial_acquisition")
        self.raw_aerial_pose, matched_bridge_status = accepted[0]
        event = self.source_gate.offer(self._source_measurement(
            self.raw_aerial_pose, "PUBLISHED"))
        if event.state != "FORWARDED":
            raise RuntimeError("aerial source was not forwarded")
        self.forwarded_pose = copy.deepcopy(self.raw_aerial_pose)
        self.forwarded_key = _key(self.forwarded_pose)
        self.forwarded_bridge_status = matched_bridge_status
        # Coarse perception ends when the accepted, key-matched measurement
        # is available.  Landing is separately audited as UAV lifecycle time
        # and must not inflate the source comparison against Ground search.
        self.source_finished = time.monotonic()
        self._abort_and_land_p450()
        self._stop_child("source")
        self._remove_occlusion_obstacles()
        self._spawn_traversal_obstacle()
        self._wait_occlusion_costmap_clear()
        self._wait_traversal_costmap()
        self._publish_coarse_once()
        return True

    def _run_downstream(self):
        self._phase("COMMON_DOWNSTREAM")
        self._wait(lambda: (self.ground_task_status or {}).get("state") in
                   ("SUCCEEDED", "FAILED"), self.timeouts["ground_task"],
                   "common_ground_task")
        status = self.ground_task_status
        if status.get("state") != "SUCCEEDED":
            self.failure_stage = status.get("failure_type") or "downstream"
            self._phase("SCIENTIFIC_FAILURE", self.failure_stage)
            return False
        self._phase("TASK_SUCCEEDED")
        return True

    def _coarse_error(self):
        if self.forwarded_pose is None:
            return None
        truth = self.scenario.brick_pose
        estimate = self.forwarded_pose.pose.position
        xy = math.hypot(estimate.x - truth[0], estimate.y - truth[1])
        z = abs(estimate.z - truth[2])
        return {"xy": xy, "z": z, "position": math.hypot(xy, z),
                "yaw": _yaw_error_pi(_yaw(self.forwarded_pose.pose.orientation),
                                     truth[3])}

    def _refine_error(self):
        if self.refined_pose is None:
            return None
        # Frozen Ground output is base_link.  Use its original stamp; never
        # query latest TF for the quantitative record.
        try:
            transform = self.tf_buffer.lookup_transform(
                "odom", self.refined_pose.header.frame_id,
                self.refined_pose.header.stamp, rospy.Duration(1.0))
            import tf2_geometry_msgs
            transformed = tf2_geometry_msgs.do_transform_pose(
                self.refined_pose, transform)
        except tf2_ros.TransformException:
            return None
        truth = self.scenario.brick_pose
        position = transformed.pose.position
        xy = math.hypot(position.x - truth[0], position.y - truth[1])
        z = abs(position.z - truth[2])
        return {"xy": xy, "z": z, "position": math.hypot(xy, z),
                "yaw": _yaw_error_pi(_yaw(transformed.pose.orientation), truth[3]),
                "pose": _pose_document(transformed)}

    def _navigation_error(self):
        if self.approach_pose is None or self.latest_odom is None:
            return None
        target = self.approach_pose.pose.position
        target_yaw = _yaw(self.approach_pose.pose.orientation)
        return {"xy": math.hypot(self.latest_odom[0] - target.x,
                                 self.latest_odom[1] - target.y),
                "yaw": abs(_normalize(self.latest_odom[2] - target_yaw))}

    def _build_result(self):
        status = self.ground_task_status or {}
        initial_success = self.source_gate.state == "FORWARDED"
        source_time = None
        if self.source_started is not None:
            end = self.source_finished or time.monotonic()
            source_time = max(0.0, end - self.source_started)
        self.final_models = {
            name: self._model_state(name)
            for name in ("brick", "bunker_aubo", "p450_D435i_0")
        }
        initial_brick = self.initial_models.get("brick")
        final_brick = self.final_models.get("brick")
        lift = None
        if initial_brick is not None and final_brick is not None:
            lift = final_brick["position"][2] - initial_brick["position"][2]
        e2e = bool(status.get("end_to_end_success") and
                   status.get("state") == "SUCCEEDED" and lift is not None and
                   math.isfinite(lift) and lift >= 0.10)
        if not initial_success and not self.failure_stage:
            self.failure_stage = "initial_detection"
        elif initial_success and not e2e and not self.failure_stage:
            self.failure_stage = "physical_lift" if (
                status.get("end_to_end_success") and lift is not None and
                lift < 0.10) else "downstream"
        return {
            "strategy": self.strategy,
            "scenario_id": self.scenario.scenario_id,
            "difficulty": self.scenario.difficulty,
            "scenario_hash": self.scenario_hash,
            "downstream_source_hash": self.provenance["downstream_source_hash"],
            "infrastructure_complete": self.infrastructure_complete,
            "infrastructure_failure": self.infrastructure_failure,
            "terminal_recorded": True,
            "initial_detection_success": initial_success,
            "coarse_pose_error": self._coarse_error(),
            "coarse_perception_time": source_time,
            "approach_success": bool(status.get("navigation_success") or
                                     status.get("state") in
                                     ("VERIFYING_STOP", "MOVING_OBSERVATION",
                                      "REFINING", "PICKING", "VERIFYING_LIFT",
                                      "SUCCEEDED")),
            "navigation_success": bool(status.get("navigation_success")),
            "refine_success": bool(status.get("perception_success")),
            "planning_success": bool(status.get("planning_success")),
            "grasp_success": bool(status.get("grasp_success")),
            "end_to_end_success": e2e,
            "total_task_time": self._elapsed(),
            "failure_stage": self.failure_stage,
            "p450_flight_time": (self.p450_flight_time
                                  if self.strategy == "aerial" else 0.0),
            "p450_flight_distance": (self.p450_flight_distance
                                      if self.strategy == "aerial" else 0.0),
            "coarse_publish_count": self.forwarded_count,
            "source_gate_state": self.source_gate.state,
            "source_gate_reason": self.source_gate.reason,
            "forwarded_count": self.source_gate.forwarded_count,
            "DUPLICATE_IGNORED": self.source_gate.ignored_count,
            "source_key": _key_document(self.forwarded_key),
            "source_pose": (_pose_document(self.forwarded_pose)
                            if self.forwarded_pose else None),
            "ground_discovery_status": self.ground_status,
            "bridge_status": self.forwarded_bridge_status,
            "bridge_terminal_status": self.bridge_status,
            "bridge_status_history": self.bridge_status_history,
            "relay_status": self.relay_status,
            "preflight_status": self.preflight_status,
            "viewpoint_state": self.viewpoint_state,
            "approach_pose": (_pose_document(self.approach_pose)
                              if self.approach_pose else None),
            "approach_status": self.approach_status,
            "ground_task_status": self.ground_task_status,
            "refined_pose": (_pose_document(self.refined_pose)
                             if self.refined_pose else None),
            "official_pose": (_pose_document(self.official_pose)
                              if self.official_pose else None),
            "ground_refine_pose_error": self._refine_error(),
            "navigation_error": self._navigation_error(),
            "brick_lift": lift,
            "p450_landing": self.landing_audit,
            "runtime_teardown_remaining": self.runtime_teardown_remaining,
            "occlusion_obstacle_audit": self.occlusion_obstacle_audit,
            "traversal_obstacle_audit": self.traversal_obstacle_audit,
            "initial_models": self.initial_models,
            "final_models": self.final_models,
            "phase_history": self.phase_history,
            "timings": self.timings,
            "final_cmd_vel": self.latest_cmd,
            "final_odom_twist": self.latest_twist,
        }

    def _write_result(self):
        payload = self._build_result()
        temporary = self.result_file.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n",
                             encoding="utf-8")
        os.replace(str(temporary), str(self.result_file))
        rospy.loginfo("[M3_RESULT] %s", json.dumps(payload, sort_keys=True))

    def _cleanup(self):
        if self.cleaned:
            return
        self.cleaned = True
        self.zero_pub.publish(Twist())
        for name in list(self.children):
            self._stop_child(name)

    def run(self):
        return_code = 0
        try:
            rospy.wait_for_service("/gazebo/get_model_state",
                                   timeout=self.timeouts["world_ready"])
            self._wait(lambda: self._model_state("brick") is not None,
                       self.timeouts["world_ready"], "world_ready")
            self._capture_initial_models()
            if self.strategy == "ground":
                acquired = self._run_ground_source()
            else:
                acquired = self._run_aerial_source()
            if acquired:
                self._run_downstream()
            self.infrastructure_complete = True
        except (RuntimeError, ValueError, SourceGateError,
                rospy.ROSException, rospy.ServiceException) as error:
            self.infrastructure_failure = str(error)
            self.failure_stage = self.failure_stage or "infrastructure"
            self._phase("INFRASTRUCTURE_FAILED", self.infrastructure_failure)
            return_code = 2
        finally:
            self._cleanup()
            self._write_result()
        return return_code


def main():
    rospy.init_node("m3_trial_orchestrator")
    return M3TrialOrchestrator().run()


if __name__ == "__main__":
    raise SystemExit(main())
