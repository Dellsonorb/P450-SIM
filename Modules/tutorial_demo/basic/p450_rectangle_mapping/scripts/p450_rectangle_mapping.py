#!/usr/bin/env python3
"""Automated P450 rectangle mapping mission using Prometheus control APIs."""

import csv
import os
import signal
import subprocess
import sys
import threading
from datetime import datetime
from pathlib import Path

import rospy
import yaml
from mavros_msgs.msg import State as MavrosState
from nav_msgs.msg import Odometry
from prometheus_msgs.msg import UAVCommand, UAVControlState, UAVSetup, UAVState
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

# catkin_install_python generates relay scripts in devel/lib.  Resolve the
# sibling mission core from this source file so the relay is never imported as
# a module (its exec namespace is intentionally isolated by catkin).
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rectangle_mission_core import MissionConfig, MissionState, RectangleMission, compute_metrics


class RectangleMappingNode:
    def __init__(self):
        self.uav_id = int(rospy.get_param("~uav_id", 1))
        self.config = MissionConfig(
            side_length=float(rospy.get_param("~side_length", 4.0)),
            flight_height=float(rospy.get_param("~flight_height", 1.5)),
            route_origin_x=float(rospy.get_param("~route_origin_x", 0.0)),
            route_origin_y=float(rospy.get_param("~route_origin_y", -1.0)),
            arrival_tolerance=float(rospy.get_param("~arrival_tolerance", 0.30)),
            corner_hover_time=float(rospy.get_param("~corner_hover_time", 2.0)),
            waypoint_timeout=float(rospy.get_param("~waypoint_timeout", 30.0)),
        )
        self.cruise_speed = float(rospy.get_param("~cruise_speed", 0.5))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 30.0))
        self.setup_timeout = float(rospy.get_param("~setup_timeout", 30.0))
        self.landing_timeout = float(rospy.get_param("~landing_timeout", 30.0))
        self.health_timeout = float(rospy.get_param("~health_timeout", 2.0))
        self.sample_sync_tolerance = float(rospy.get_param("~sample_sync_tolerance", 0.2))
        self.disarm_confirm_time = float(rospy.get_param("~disarm_confirm_time", 1.0))
        self.record_bag = bool(rospy.get_param("~record_bag", True))
        self.record_raw_d435i = bool(rospy.get_param("~record_raw_d435i", False))
        root = Path(os.path.expanduser(rospy.get_param(
            "~output_root", "~/.ros/p450_rectangle_mapping"
        )))
        self.output_dir = root / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.output_dir.mkdir(parents=True, exist_ok=False)

        self.mission = RectangleMission(self.config)
        self.phase_started = rospy.Time.now().to_sec()
        self.takeoff_arrival_started = None
        self.preflight_ready_started = None
        self.health_failure_started = None
        self.landing_timeout_reported = False
        self.disarm_confirm_started = None
        self.last_command_time = 0.0
        self.command_id = 0
        self.finalizing = False
        self.bag_process = None
        self.artifacts = {}

        self.uav_state = None
        self.control_state = None
        self.mavros_state = None
        self.fast_lio_odom = None
        self.ground_truth = None
        self.last_uav_state = 0.0
        self.last_control_state = 0.0
        self.last_mavros_state = 0.0
        self.last_fast_lio = 0.0
        self.last_ground_truth = 0.0
        self.last_lidar = 0.0
        self.uav_state_stamp = 0.0
        self.fast_lio_stamp = 0.0
        self.ground_truth_stamp = 0.0
        self.stamp_offsets = {}
        self.route_px4_track = []
        self.route_fast_lio_track = []
        self.route_truth_track = []
        self.completed_waypoints = 0
        self.mission_started_at = None
        self.route_started_at = None
        self.route_finished_at = None

        prefix = "/uav{}/".format(self.uav_id)
        self.command_pub = rospy.Publisher(prefix + "prometheus/command", UAVCommand, queue_size=10)
        self.setup_pub = rospy.Publisher(prefix + "prometheus/setup", UAVSetup, queue_size=10)
        self.state_pub = rospy.Publisher("~state", String, queue_size=1, latch=True)
        rospy.Subscriber(prefix + "prometheus/state", UAVState, self._uav_state_cb, queue_size=10)
        rospy.Subscriber(prefix + "prometheus/control_state", UAVControlState,
                         self._control_state_cb, queue_size=10)
        rospy.Subscriber(prefix + "mavros/state", MavrosState, self._mavros_state_cb, queue_size=10)
        rospy.Subscriber("/Odometry", Odometry, self._fast_lio_cb, queue_size=20)
        rospy.Subscriber(prefix + "prometheus/ground_truth", Odometry,
                         self._ground_truth_cb, queue_size=20)
        rospy.Subscriber(prefix + "livox/lidar", rospy.AnyMsg, self._lidar_cb, queue_size=1)
        rospy.Service("~abort", Trigger, self._abort_cb)

        self.event_file = (self.output_dir / "mission_events.csv").open("w", newline="")
        self.event_writer = csv.writer(self.event_file)
        self.event_writer.writerow(["wall_time", "ros_time", "state", "event", "detail"])
        self.trajectory_file = (self.output_dir / "trajectory.csv").open("w", newline="")
        self.trajectory_writer = csv.writer(self.trajectory_file)
        self.trajectory_writer.writerow([
            "ros_time", "phase", "px4_x", "px4_y", "px4_z",
            "fast_lio_x", "fast_lio_y", "fast_lio_z",
            "truth_x", "truth_y", "truth_z",
        ])
        self._write_mission_yaml()
        self._event("node_started", str(self.output_dir))
        if self.record_bag:
            self._start_rosbag(prefix)
        rospy.on_shutdown(self._on_shutdown)
        self.timer = rospy.Timer(rospy.Duration(0.1), self._tick)

    def _write_mission_yaml(self):
        data = {
            "uav_id": self.uav_id,
            "side_length": self.config.side_length,
            "flight_height": self.config.flight_height,
            "cruise_speed": self.cruise_speed,
            "arrival_tolerance": self.config.arrival_tolerance,
            "corner_hover_time": self.config.corner_hover_time,
            "waypoint_timeout": self.config.waypoint_timeout,
            "takeoff_timeout": self.takeoff_timeout,
            "setup_timeout": self.setup_timeout,
            "landing_timeout": self.landing_timeout,
            "sample_sync_tolerance": self.sample_sync_tolerance,
            "disarm_confirm_time": self.disarm_confirm_time,
            "waypoints": self.mission.waypoints,
        }
        with (self.output_dir / "mission.yaml").open("w") as stream:
            yaml.safe_dump(data, stream, default_flow_style=False, sort_keys=False)

    def _start_rosbag(self, prefix):
        topics = [
            prefix + "prometheus/state", prefix + "prometheus/control_state",
            prefix + "prometheus/command", prefix + "mavros/state",
            prefix + "prometheus/ground_truth", "/Odometry", "/path",
            prefix + "mid360_world_point", prefix + "mid360_point_cloud_centers",
            prefix + "mid360/octomap_binary", prefix + "d435i/octomap_binary",
            "/tf", "/tf_static",
        ]
        if self.record_raw_d435i:
            topics.append(prefix + "camera/depth/color/points")
        command = ["rosbag", "record", "-O", str(self.output_dir / "rectangle_mapping.bag")] + topics
        try:
            self.bag_process = subprocess.Popen(command, preexec_fn=os.setsid)
            self.artifacts["rectangle_mapping.bag"] = False
        except OSError as error:
            rospy.logerr("Unable to start rosbag: %s", error)
            self._event("rosbag_start_failed", str(error))

    def _uav_state_cb(self, msg):
        self.uav_state = msg
        self.last_uav_state = rospy.Time.now().to_sec()
        self.uav_state_stamp = self._message_stamp(msg, self.last_uav_state, "uav_state")

    def _control_state_cb(self, msg):
        self.control_state = msg
        self.last_control_state = rospy.Time.now().to_sec()

    def _mavros_state_cb(self, msg):
        self.mavros_state = msg
        self.last_mavros_state = rospy.Time.now().to_sec()

    def _fast_lio_cb(self, msg):
        self.fast_lio_odom = msg
        self.last_fast_lio = rospy.Time.now().to_sec()
        self.fast_lio_stamp = self._message_stamp(msg, self.last_fast_lio, "fast_lio")

    def _ground_truth_cb(self, msg):
        self.ground_truth = msg
        self.last_ground_truth = rospy.Time.now().to_sec()
        self.ground_truth_stamp = self._message_stamp(
            msg, self.last_ground_truth, "ground_truth"
        )

    def _lidar_cb(self, _msg):
        self.last_lidar = rospy.Time.now().to_sec()

    def _abort_cb(self, _request):
        if self.mission.state in (MissionState.COMPLETE, MissionState.ABORTED):
            return TriggerResponse(False, "mission already finished")
        self._begin_abort("operator_request")
        return TriggerResponse(True, "safe abort requested")

    def _event(self, event, detail=""):
        self.event_writer.writerow([
            datetime.now().isoformat(), rospy.Time.now().to_sec(),
            self.mission.state.value, event, detail,
        ])
        self.event_file.flush()
        rospy.loginfo("[rectangle_mapping] %s: %s", event, detail)

    def _transition(self, state, event, detail=""):
        self.mission.state = state
        self.phase_started = rospy.Time.now().to_sec()
        self.state_pub.publish(String(data=state.value))
        self._event(event, detail)

    @staticmethod
    def _xyz_from_odom(msg):
        point = msg.pose.pose.position
        return (float(point.x), float(point.y), float(point.z))

    def _message_stamp(self, msg, receive_time, source):
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        value = stamp.to_sec() if stamp is not None else 0.0
        if value <= 0.0:
            return receive_time
        # Gazebo ground truth uses simulation-elapsed seconds while this stack
        # intentionally runs ROS on wall time. Those epochs cannot be aligned
        # by a constant offset because real-time factor varies, so reception
        # time is the only common clock for that source.
        if abs(receive_time - value) > 3600.0:
            return receive_time
        offset = self.stamp_offsets.setdefault(source, receive_time - value)
        normalized = value + offset
        # PX4/Gazebo can reset a source clock. Re-anchor that one source while
        # keeping header-time deltas for normal queued-message synchronization.
        if abs(normalized - receive_time) > self.health_timeout:
            offset = receive_time - value
            self.stamp_offsets[source] = offset
            normalized = value + offset
        return normalized

    def _fresh(self, stamp, now):
        return stamp > 0.0 and now - stamp <= self.health_timeout

    def _preflight_ready(self, now):
        return bool(
            self.uav_state is not None
            and self.control_state is not None
            and self.mavros_state is not None
            and self.mavros_state.connected
            and not self.uav_state.armed
            and self.uav_state.odom_valid
            and self.uav_state.gps_status >= UAVState.GPS_FIX_TYPE_3D_FIX
            and not self.control_state.failsafe
            and self._fresh(self.last_uav_state, now)
            and self._fresh(self.last_control_state, now)
            and self._fresh(self.last_mavros_state, now)
            and self._fresh(self.last_fast_lio, now)
            and self._fresh(self.last_lidar, now)
        )

    def _flight_health_ok(self, now):
        control_available = bool(
            self.mission.state in (MissionState.ARMING, MissionState.ENTER_COMMAND_CONTROL)
            or self._command_control_available(now)
        )
        return bool(
            self.uav_state is not None and self.control_state is not None
            and self.mavros_state is not None and self.mavros_state.connected
            and self.uav_state.odom_valid and not self.control_state.failsafe
            and control_available
            and self._fresh(self.last_uav_state, now)
            and self._fresh(self.last_control_state, now)
            and self._fresh(self.last_mavros_state, now)
            and self._fresh(self.last_fast_lio, now)
            and self._fresh(self.last_lidar, now)
        )

    def _confirmed_disarmed(self, now):
        observations_fresh = bool(
            self.uav_state is not None and self.mavros_state is not None
            and self._fresh(self.last_uav_state, now)
            and self._fresh(self.last_mavros_state, now)
        )
        both_disarmed = bool(
            observations_fresh
            and not self.uav_state.armed
            and not self.mavros_state.armed
        )
        if not both_disarmed:
            self.disarm_confirm_started = None
            return False
        if self.disarm_confirm_started is None:
            self.disarm_confirm_started = now
            return False
        return now - self.disarm_confirm_started >= self.disarm_confirm_time

    def _publish_setup(self, cmd, arming=False, control_state="", px4_mode=""):
        message = UAVSetup()
        message.header.stamp = rospy.Time.now()
        message.cmd = cmd
        message.arming = arming
        message.control_state = control_state
        message.px4_mode = px4_mode
        self.setup_pub.publish(message)

    def _publish_command(self, agent_cmd, position=None):
        message = UAVCommand()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "ENU"
        message.Agent_CMD = agent_cmd
        message.Control_Level = UAVCommand.DEFAULT_CONTROL
        if position is not None:
            message.Move_mode = UAVCommand.XYZ_POS
            message.position_ref = list(position)
            message.yaw_ref = 0.0
        self.command_id += 1
        message.Command_ID = self.command_id
        self.command_pub.publish(message)

    def _command_control_available(self, now):
        return bool(
            self.control_state is not None
            and self._fresh(self.last_control_state, now)
            and self.control_state.control_state == UAVControlState.COMMAND_CONTROL
        )

    def _record_trajectory(self, now):
        if self.uav_state is None or self.fast_lio_odom is None or self.ground_truth is None:
            return
        receive_times = (self.last_uav_state, self.last_fast_lio, self.last_ground_truth)
        if not all(self._fresh(stamp, now) for stamp in receive_times):
            return
        measurement_times = (
            self.uav_state_stamp, self.fast_lio_stamp, self.ground_truth_stamp,
        )
        if max(measurement_times) - min(measurement_times) > self.sample_sync_tolerance:
            return
        px4 = tuple(float(value) for value in self.uav_state.position)
        fast_lio = self._xyz_from_odom(self.fast_lio_odom)
        truth = self._xyz_from_odom(self.ground_truth)
        if (
            self.mission.state == MissionState.WAYPOINT
            and self.mission.waypoint_index >= 1
        ):
            self.route_px4_track.append(px4)
            self.route_fast_lio_track.append(fast_lio)
            self.route_truth_track.append(truth)
        self.trajectory_writer.writerow([
            now, self.mission.state.value, *px4, *fast_lio, *truth,
        ])
        self.trajectory_file.flush()

    def _begin_abort(self, reason):
        self.mission.request_abort(reason)
        now = rospy.Time.now().to_sec()
        self.phase_started = now
        self.disarm_confirm_started = None
        self._event("abort_requested", reason)
        if self._command_control_available(now):
            self._publish_command(UAVCommand.Current_Pos_Hover)
        else:
            self._publish_setup(UAVSetup.SET_PX4_MODE, px4_mode="AUTO.LAND")
        self.last_command_time = now

    def _request_landing(self, now):
        if self._command_control_available(now):
            self._publish_command(UAVCommand.Land)
        else:
            self._publish_setup(UAVSetup.SET_PX4_MODE, px4_mode="AUTO.LAND")
        self.last_command_time = now

    def _start_saving(self, event):
        self._transition(MissionState.SAVING, event, self.mission.failure_reason)
        self.finalizing = True
        threading.Thread(target=self._finalize, daemon=True).start()

    def _tick(self, _event):
        if self.finalizing:
            return
        now = rospy.Time.now().to_sec()
        self._record_trajectory(now)

        active = self.mission.state in (
            MissionState.ARMING, MissionState.ENTER_COMMAND_CONTROL,
            MissionState.TAKEOFF, MissionState.WAYPOINT,
        )
        if active and not self._flight_health_ok(now):
            if self.health_failure_started is None:
                self.health_failure_started = now
            elif now - self.health_failure_started >= 1.0:
                self._begin_abort("flight_health_lost")
                return
        else:
            self.health_failure_started = None

        if self.mission.state == MissionState.PREFLIGHT:
            if self._preflight_ready(now):
                if self.preflight_ready_started is None:
                    self.preflight_ready_started = now
                elif now - self.preflight_ready_started >= 2.0:
                    self.mission_started_at = now
                    self._transition(MissionState.ARMING, "preflight_passed")
            else:
                self.preflight_ready_started = None
            return

        if self.mission.state == MissionState.ARMING:
            if self.uav_state is not None and self.uav_state.armed:
                self._transition(MissionState.ENTER_COMMAND_CONTROL, "armed")
            elif now - self.phase_started > self.setup_timeout:
                self._begin_abort("arming_timeout")
            elif now - self.last_command_time >= 1.0:
                self._publish_setup(UAVSetup.ARMING, arming=True)
                self.last_command_time = now
            return

        if self.mission.state == MissionState.ENTER_COMMAND_CONTROL:
            if self.control_state is not None and (
                self.control_state.control_state == UAVControlState.COMMAND_CONTROL
            ):
                self._transition(MissionState.TAKEOFF, "command_control_entered")
                self._publish_command(UAVCommand.Init_Pos_Hover)
                self.last_command_time = now
            elif now - self.phase_started > self.setup_timeout:
                self._begin_abort("command_control_timeout")
            elif now - self.last_command_time >= 1.0:
                self._publish_setup(UAVSetup.SET_CONTROL_MODE, control_state="COMMAND_CONTROL")
                self.last_command_time = now
            return

        if self.mission.state == MissionState.TAKEOFF:
            if now - self.phase_started > self.takeoff_timeout:
                self._begin_abort("takeoff_timeout")
                return
            if now - self.last_command_time >= 1.0:
                self._publish_command(UAVCommand.Init_Pos_Hover)
                self.last_command_time = now
            if self.uav_state is None:
                return
            height_error = abs(float(self.uav_state.position[2]) - self.config.flight_height)
            if height_error <= self.config.arrival_tolerance:
                if self.takeoff_arrival_started is None:
                    self.takeoff_arrival_started = now
                elif now - self.takeoff_arrival_started >= 2.0:
                    self.mission.begin_route(now)
                    self.route_started_at = now
                    self._transition(
                        MissionState.WAYPOINT, "takeoff_complete",
                        "height={:.3f}".format(self.uav_state.position[2]),
                    )
            else:
                self.takeoff_arrival_started = None
            return

        if self.mission.state == MissionState.WAYPOINT:
            if now - self.last_command_time >= 0.5:
                self._publish_command(UAVCommand.Move, self.mission.current_waypoint)
                self.last_command_time = now
            previous_index = self.mission.waypoint_index
            if self.uav_state is not None and self.mission.observe_position(self.uav_state.position, now):
                self.completed_waypoints += 1
                self._event("waypoint_complete", str(previous_index))
                if self.mission.state == MissionState.LANDING:
                    self.route_finished_at = now
                    self._transition(MissionState.LANDING, "route_complete")
                    self._request_landing(now)
            elif self.mission.state == MissionState.ABORTING:
                self._begin_abort(self.mission.failure_reason)
            return

        if self.mission.state == MissionState.ABORTING:
            if self._confirmed_disarmed(now):
                self._start_saving("abort_disarmed")
                return
            if now - self.last_command_time >= 1.0:
                if self._command_control_available(now) and now - self.phase_started < 2.0:
                    self._publish_command(UAVCommand.Current_Pos_Hover)
                    self.last_command_time = now
                elif now - self.phase_started < 2.0:
                    self._publish_setup(UAVSetup.SET_PX4_MODE, px4_mode="AUTO.LAND")
                    self.last_command_time = now
            if now - self.phase_started >= 2.0:
                self._transition(MissionState.LANDING, "abort_landing", self.mission.failure_reason)
                self._request_landing(now)
            return

        if self.mission.state == MissionState.LANDING:
            if self._confirmed_disarmed(now):
                self._start_saving("landed_disarmed")
                return
            elif (
                now - self.phase_started > self.landing_timeout
                and not self.landing_timeout_reported
            ):
                self.mission.failure_reason = self.mission.failure_reason or "landing_timeout"
                self.landing_timeout_reported = True
                self._event("landing_timeout_continuing_until_disarmed")
            if now - self.last_command_time >= 1.0:
                self._request_landing(now)

    def _save_fast_lio_pcd(self):
        path = self.output_dir / "mid360_map.pcd"
        rospy.set_param("/laserMapping/pcd_save_path", str(path))
        try:
            rospy.wait_for_service("/laserMapping/save_pcd", timeout=5.0)
            response = rospy.ServiceProxy("/laserMapping/save_pcd", Trigger)()
            self.artifacts[path.name] = bool(response.success and path.exists())
            self._event("pcd_save", response.message)
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.artifacts[path.name] = False
            self._event("pcd_save_failed", str(error))

    def _save_octomap(self, sensor):
        filenames = {
            "mid360": "mid360_octomap.bt",
            "d435i": "d435i_octomap.bt",
        }
        path = self.output_dir / filenames[sensor]
        topic = "/uav{}/{}/octomap_full".format(self.uav_id, sensor)
        command = ["rosrun", "octomap_server", "octomap_saver", "-f", str(path),
                   "/octomap_full:=" + topic]
        try:
            result = subprocess.run(command, timeout=15.0, check=False,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    universal_newlines=True)
            self.artifacts[path.name] = result.returncode == 0 and path.exists()
            self._event(sensor + "_octomap_save", result.stdout.strip())
        except (OSError, subprocess.TimeoutExpired) as error:
            self.artifacts[path.name] = False
            self._event(sensor + "_octomap_save_failed", str(error))

    def _stop_rosbag(self):
        if self.bag_process is None:
            return
        try:
            os.killpg(os.getpgid(self.bag_process.pid), signal.SIGINT)
            self.bag_process.wait(timeout=10.0)
        except (OSError, subprocess.TimeoutExpired):
            try:
                os.killpg(os.getpgid(self.bag_process.pid), signal.SIGTERM)
                self.bag_process.wait(timeout=5.0)
            except OSError:
                pass
            except subprocess.TimeoutExpired:
                self.bag_process.kill()
                self.bag_process.wait()
        bag = self.output_dir / "rectangle_mapping.bag"
        active = self.output_dir / "rectangle_mapping.bag.active"
        self.artifacts[bag.name] = bool(
            self.bag_process.returncode == 0
            and bag.exists() and bag.stat().st_size > 4096
            and not active.exists()
        )

    def _finalize(self):
        self._save_fast_lio_pcd()
        self._save_octomap("mid360")
        self._save_octomap("d435i")
        self._stop_rosbag()
        required_artifacts = ["mid360_map.pcd", "mid360_octomap.bt", "d435i_octomap.bt"]
        if self.record_bag:
            required_artifacts.append("rectangle_mapping.bag")
        artifacts_ok = all(self.artifacts.get(name, False) for name in required_artifacts)
        failure_reason = self.mission.failure_reason
        if not artifacts_ok and not failure_reason:
            failure_reason = "artifact_save_failed"
            self.mission.failure_reason = failure_reason
        metrics = compute_metrics(self.route_px4_track, self.route_fast_lio_track,
                                  self.route_truth_track)
        metrics.update({
            "mission_success": not bool(failure_reason) and artifacts_ok,
            "failure_reason": failure_reason,
            "completed_waypoints": self.completed_waypoints,
            "expected_waypoints": len(self.mission.waypoints),
            "mission_duration_s": (
                rospy.Time.now().to_sec() - self.mission_started_at
                if self.mission_started_at is not None else float("nan")
            ),
            "route_duration_s": (
                self.route_finished_at - self.route_started_at
                if self.route_started_at is not None and self.route_finished_at is not None
                else float("nan")
            ),
            "artifacts": self.artifacts,
        })
        with (self.output_dir / "metrics.yaml").open("w") as stream:
            yaml.safe_dump(metrics, stream, default_flow_style=False, sort_keys=False)
        final_state = MissionState.COMPLETE if metrics["mission_success"] else MissionState.ABORTED
        self.mission.state = final_state
        self._event("mission_finished", final_state.value)
        self.state_pub.publish(String(data=final_state.value))
        self.event_file.close()
        self.trajectory_file.close()
        rospy.signal_shutdown("rectangle mapping mission finished")

    def _on_shutdown(self):
        if self.bag_process is not None and self.bag_process.poll() is None:
            self._stop_rosbag()
        if not self.event_file.closed:
            self.event_file.close()
        if not self.trajectory_file.closed:
            self.trajectory_file.close()


def main():
    rospy.init_node("p450_rectangle_mapping")
    RectangleMappingNode()
    rospy.spin()


if __name__ == "__main__":
    main()
