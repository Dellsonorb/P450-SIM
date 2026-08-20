#!/usr/bin/env python
from __future__ import division

import json
import math
import sys
import threading
import time
from collections import deque

import actionlib
import moveit_commander
import numpy as np
import rospy
import tf.transformations as transformations
import tf2_geometry_msgs
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import (FollowJointTrajectoryAction,
                              FollowJointTrajectoryGoal)
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker

from brick_initial_discovery.coarse_gate import CoarsePoseGate, PoseSample
from brick_initial_discovery.image_gate import (geometry_is_acceptable,
                                                 mask_touches_border)
from brick_initial_discovery.search_state import SearchState
from brick_initial_discovery.trajectory_execution import (
    ArrivalTracker, PlannedTrajectoryExecutor, ReadyTrajectoryExecutor)
from brick_rgbd_perception.brick_geometry import oriented_brick_geometry


class JointStateArrivalMonitor(object):
    def __init__(self, joint_names):
        self.joint_names = list(joint_names)
        self.tracker = ArrivalTracker(self.joint_names)
        self.condition = threading.Condition()
        self.waiting = False
        self.reached = False
        self.last_error = None
        self.position_tolerance = None
        self.velocity_tolerance = None
        self.stable_duration = None
        self.previous_positions = None
        self.previous_stamp = None
        self.current_positions = None

    def callback(self, message):
        stamp = time.time()
        positions = list(message.position)
        velocities = list(message.velocity)
        if len(velocities) != len(message.name):
            current = dict(zip(message.name, positions))
            velocities = []
            elapsed = None if self.previous_stamp is None else \
                stamp - self.previous_stamp
            for name in message.name:
                if self.previous_positions is None or elapsed is None or \
                        elapsed <= 1e-6 or name not in self.previous_positions:
                    velocities.append(float('inf'))
                else:
                    velocities.append(
                        (current[name] - self.previous_positions[name]) /
                        elapsed)
            self.previous_positions = current
            self.previous_stamp = stamp
        with self.condition:
            self.current_positions = dict(zip(message.name, positions))
            if not self.waiting:
                return
            reached, error = self.tracker.observe(
                stamp, list(message.name), positions, velocities,
                self.position_tolerance, self.velocity_tolerance,
                self.stable_duration)
            self.reached = reached
            self.last_error = error
            self.condition.notify_all()

    def wait_until_stable(self, target, timeout, position_tolerance,
                          velocity_tolerance, stable_duration):
        deadline = time.time() + timeout
        with self.condition:
            self.tracker.reset(target)
            self.waiting = True
            self.reached = False
            self.last_error = None
            self.position_tolerance = position_tolerance
            self.velocity_tolerance = velocity_tolerance
            self.stable_duration = stable_duration
            while not rospy.is_shutdown() and time.time() < deadline and \
                    not self.reached:
                self.condition.wait(min(0.05, max(0.0,
                                                  deadline - time.time())))
            reached = self.reached
            error = self.last_error
            self.waiting = False
            return reached, error

    def current_max_error(self, target):
        with self.condition:
            if self.current_positions is None or not all(
                    name in self.current_positions for name in self.joint_names):
                return None
            return max(abs(self.current_positions[name] - value)
                       for name, value in zip(self.joint_names, target))


class InitialDiscoveryNode(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.joint_names = rospy.get_param('~joint_names')
        self.views = rospy.get_param('~views')
        self.ready_positions = rospy.get_param('~ready_positions')
        self.ready_duration = float(rospy.get_param('~ready_duration', 5.0))
        self._validate_configuration()
        self.machine = SearchState([view['name'] for view in self.views])
        self.settle_time = float(rospy.get_param('~settle_time', 0.7))
        self.view_timeout = float(rospy.get_param('~view_timeout', 3.0))
        self.joint_state_timeout = float(rospy.get_param(
            '~joint_state_timeout', 12.0))
        self.move_group_name = rospy.get_param('~move_group', 'manipulator')
        self.trajectory_action = rospy.get_param(
            '~trajectory_action',
            '/arm_controller/follow_joint_trajectory')
        self.controller_wait_timeout = float(rospy.get_param(
            '~controller_wait_timeout', 20.0))
        self.planning_time = float(rospy.get_param('~planning_time', 5.0))
        self.planning_attempts = int(rospy.get_param(
            '~planning_attempts', 3))
        self.velocity_scaling = float(rospy.get_param(
            '~velocity_scaling', 0.30))
        self.acceleration_scaling = float(rospy.get_param(
            '~acceleration_scaling', 0.30))
        self.plan_endpoint_tolerance = float(rospy.get_param(
            '~plan_endpoint_tolerance', 0.01))
        self.trajectory_timeout_margin = float(rospy.get_param(
            '~trajectory_timeout_margin', 4.0))
        self.arrival_timeout = float(rospy.get_param(
            '~arrival_timeout', 3.0))
        self.arrival_position_tolerance = float(rospy.get_param(
            '~arrival_position_tolerance', 0.02))
        self.arrival_velocity_tolerance = float(rospy.get_param(
            '~arrival_velocity_tolerance', 0.03))
        self.arrival_stable_duration = float(rospy.get_param(
            '~arrival_stable_duration', 0.25))
        self.trajectory_start_delay = float(rospy.get_param(
            '~trajectory_start_delay', 0.10))
        self.input_frame = rospy.get_param(
            '~required_input_frame', 'aubo_i5_base_link')
        self.output_frame = rospy.get_param('~output_frame', 'odom')
        self.tf_timeout = float(rospy.get_param('~tf_timeout', 0.15))
        self.cloud_pose_slop = float(rospy.get_param(
            '~cloud_pose_slop', 0.04))
        self.image_border_margin = int(rospy.get_param(
            '~image_border_margin', 4))
        self.border_complete_coverage = float(rospy.get_param(
            '~border_complete_coverage', 0.92))
        self.gate = CoarsePoseGate(
            rospy.get_param('~min_samples', 5),
            rospy.get_param('~min_sample_span', 0.25),
            rospy.get_param('~max_xy_spread', 0.08),
            rospy.get_param('~max_z_spread', 0.04),
            rospy.get_param('~max_yaw_spread', 0.20),
            rospy.get_param('~min_points', 250))
        self.scenario_id = rospy.get_param('~scenario_id', 'manual_demo')
        self.brick_geometry = oriented_brick_geometry(
            float(rospy.get_param('~brick_length', 0.240)),
            float(rospy.get_param('~brick_width', 0.115)),
            float(rospy.get_param('~brick_height', 0.053)),
            rospy.get_param('~brick_orientation_mode', 'flat'))

        self.pose_pub = rospy.Publisher(
            rospy.get_param('~output_topic',
                            '/ground_pick/known_brick_pose'),
            PoseStamped, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(
            rospy.get_param('~status_topic',
                            '/ground_pick/initial_discovery_status'),
            String, queue_size=10, latch=True)
        self.marker_pub = rospy.Publisher(
            rospy.get_param('~marker_topic',
                            '/ground_pick/initial_discovery_marker'),
            Marker, queue_size=1, latch=True)
        self.zero_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.tf_buffer = tf2_ros.Buffer(rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.clouds = deque(maxlen=60)
        self.masks = deque(maxlen=60)
        self.qualities = deque(maxlen=60)
        self.samples = []
        self.active_view = False
        self.not_before = float('inf')
        self.accepted_result = None
        self.started_wall = None
        self.last_status = None
        self.border_rejections = 0
        self.motion_history = []
        self.last_motion = None
        self.ready_motion = None
        self.move_group = None
        self.arm_client = None
        self.motion_executor = None
        self.arrival_monitor = JointStateArrivalMonitor(self.joint_names)

        rospy.Subscriber(rospy.get_param(
            '~cloud_topic', '/brick_rgbd_perception/points'), PointCloud2,
            self.cloud_callback, queue_size=20)
        rospy.Subscriber(rospy.get_param(
            '~mask_topic', '/brick_rgbd_perception/mask'), Image,
            self.mask_callback, queue_size=20)
        rospy.Subscriber(rospy.get_param(
            '~quality_topic', '/ground_pick/coarse_pose_quality'),
            Vector3Stamped, self.quality_callback, queue_size=20)
        rospy.Subscriber(rospy.get_param(
            '~pose_topic', '/ground_pick/coarse_pose_base'), PoseStamped,
            self.pose_callback, queue_size=20)
        rospy.Subscriber('/joint_states', JointState,
                         self.arrival_monitor.callback, queue_size=50)
        rospy.on_shutdown(self.shutdown)
        self.publish_status(force=True)
        worker = threading.Thread(target=self.run_search,
                                  name='initial_brick_search')
        worker.daemon = True
        worker.start()

    def _validate_configuration(self):
        if len(self.joint_names) != 6 or not self.views:
            raise ValueError('search requires six joint names and one view')
        if len(self.ready_positions) != 6 or self.ready_duration <= 0.0 or \
                not all(self._finite(float(value))
                        for value in self.ready_positions):
            raise ValueError('ready trajectory must be finite and six-dimensional')
        names = set()
        for view in self.views:
            if set(view.keys()) != set(('name', 'positions')):
                raise ValueError('each view needs name and positions')
            if view['name'] in names or len(view['positions']) != 6:
                raise ValueError('view names must be unique and six-dimensional')
            if not all(self._finite(float(value))
                       for value in view['positions']):
                raise ValueError('view positions must be finite')
            names.add(view['name'])

    @staticmethod
    def _finite(value):
        return not math.isnan(value) and not math.isinf(value)

    def cloud_callback(self, message):
        stamp = message.header.stamp.to_sec()
        with self.lock:
            self.clouds.append((stamp, int(message.width * message.height)))

    def mask_callback(self, message):
        if message.encoding not in ('mono8', '8UC1') or \
                message.step < message.width:
            return
        values = np.frombuffer(message.data, dtype=np.uint8)
        if values.size != message.step * message.height:
            return
        image = values.reshape((message.height, message.step))[:,
                                                               :message.width]
        clipped = mask_touches_border(image, self.image_border_margin)
        with self.lock:
            self.masks.append((message.header.stamp.to_sec(), clipped))

    def quality_callback(self, message):
        values = (message.vector.x, message.vector.y, message.vector.z)
        if not all(self._finite(value) for value in values):
            return
        with self.lock:
            self.qualities.append((message.header.stamp.to_sec(),
                                   message.vector.x, message.vector.y))

    def matching_point_count(self, stamp):
        with self.lock:
            matches = [(abs(cloud_stamp - stamp), count)
                       for cloud_stamp, count in self.clouds
                       if abs(cloud_stamp - stamp) <= self.cloud_pose_slop]
        if not matches:
            return 0
        return min(matches, key=lambda item: item[0])[1]

    def image_geometry_is_acceptable(self, stamp):
        with self.lock:
            mask_matches = [(abs(mask_stamp - stamp), clipped)
                       for mask_stamp, clipped in self.masks
                       if abs(mask_stamp - stamp) <= self.cloud_pose_slop]
            quality_matches = [(abs(quality_stamp - stamp), length, width)
                               for quality_stamp, length, width in self.qualities
                               if abs(quality_stamp - stamp) <=
                               self.cloud_pose_slop]
        if not mask_matches or not quality_matches:
            return False
        clipped = min(mask_matches, key=lambda item: item[0])[1]
        quality = min(quality_matches, key=lambda item: item[0])
        return geometry_is_acceptable(
            clipped, quality[1], quality[2], self.border_complete_coverage)

    def pose_callback(self, message):
        stamp = message.header.stamp.to_sec()
        with self.lock:
            if (not self.active_view or self.machine.terminal or
                    stamp <= self.not_before or
                    message.header.frame_id != self.input_frame):
                return
        point_count = self.matching_point_count(stamp)
        if point_count < self.gate.min_points:
            return
        if not self.image_geometry_is_acceptable(stamp):
            with self.lock:
                self.border_rejections += 1
            return
        quaternion = message.pose.orientation
        components = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
        norm = math.sqrt(sum(value * value for value in components))
        if (not all(self._finite(value) for value in components) or
                norm < 1e-6 or abs(norm - 1.0) > 0.02):
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.output_frame, message.header.frame_id,
                message.header.stamp, rospy.Duration(self.tf_timeout))
            transformed = tf2_geometry_msgs.do_transform_pose(message,
                                                               transform)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            rospy.logwarn_throttle(2.0, '[INITIAL_DISCOVERY] TF skipped: %s',
                                   error)
            return
        position = transformed.pose.position
        orientation = transformed.pose.orientation
        values = (position.x, position.y, position.z, orientation.x,
                  orientation.y, orientation.z, orientation.w)
        if not all(self._finite(value) for value in values):
            return
        yaw = transformations.euler_from_quaternion(
            (orientation.x, orientation.y, orientation.z,
             orientation.w))[2]
        sample = PoseSample(stamp, position.x, position.y, position.z, yaw,
                            point_count)
        with self.lock:
            if not self.active_view or self.machine.terminal:
                return
            self.samples.append(sample)
            result = self.gate.evaluate(self.samples, self.not_before)
            if result.accepted and self.accepted_result is None:
                self.accepted_result = result

    def run_search(self):
        self.started_wall = time.time()
        motion_error = self.initialize_motion_executor()
        if motion_error is not None:
            self.reject(motion_error)
            return
        if not self.machine.start():
            self.reject('state_start_failed')
            return
        self.publish_status(force=True)
        while not rospy.is_shutdown() and not self.machine.terminal:
            view = self.views[self.machine.index]
            motion = self.move_view(view)
            if not motion.success:
                self.reject('motion_failed:{}:{}'.format(
                    view['name'], motion.detail))
                return
            rospy.rostime.wallsleep(self.settle_time)
            with self.lock:
                self.samples = []
                self.accepted_result = None
                self.not_before = rospy.Time.now().to_sec()
                self.active_view = True
            self.publish_status(force=True)
            deadline = time.time() + self.view_timeout
            result = None
            while not rospy.is_shutdown() and time.time() < deadline:
                with self.lock:
                    result = self.accepted_result
                if result is not None:
                    break
                rospy.rostime.wallsleep(0.04)
            with self.lock:
                self.active_view = False
            if result is not None:
                if self.machine.accept('stable_pose'):
                    self.publish_result(result)
                    self.publish_status(force=True)
                return
            if not self.machine.next_view():
                self.zero_pub.publish(Twist())
                self.publish_status(force=True)
                return
            self.publish_status(force=True)

    def initialize_motion_executor(self):
        try:
            rospy.wait_for_message('/joint_states', JointState,
                                   timeout=self.joint_state_timeout)
            self.arm_client = actionlib.SimpleActionClient(
                self.trajectory_action, FollowJointTrajectoryAction)
            if not self.arm_client.wait_for_server(
                    rospy.Duration(self.controller_wait_timeout)):
                return 'trajectory_controller_unavailable'
            ready_executor = ReadyTrajectoryExecutor(
                self.arm_client, self.arrival_monitor,
                self.build_ready_goal, rospy.Duration,
                GoalStatus.SUCCEEDED, self.trajectory_timeout_margin,
                self.arrival_timeout, self.arrival_position_tolerance,
                self.arrival_velocity_tolerance,
                self.arrival_stable_duration)
            ready_result = ready_executor.move(
                self.ready_positions, self.ready_duration)
            self.ready_motion = {
                'success': ready_result.success,
                'detail': ready_result.detail,
                'duration': ready_result.duration,
                'arrival_max_error': ready_result.max_error,
            }
            self.publish_status(force=True)
            if not ready_result.success:
                return 'ready_motion_failed:' + ready_result.detail
            self.move_group = moveit_commander.MoveGroupCommander(
                self.move_group_name,
                wait_for_servers=self.controller_wait_timeout)
            self.move_group.set_planning_time(self.planning_time)
            self.move_group.set_num_planning_attempts(self.planning_attempts)
            self.move_group.set_max_velocity_scaling_factor(
                self.velocity_scaling)
            self.move_group.set_max_acceleration_scaling_factor(
                self.acceleration_scaling)
            self.motion_executor = PlannedTrajectoryExecutor(
                self.joint_names, self.move_group, self.arm_client,
                self.arrival_monitor, self.build_trajectory_goal,
                rospy.Duration, GoalStatus.SUCCEEDED,
                self.plan_endpoint_tolerance,
                self.trajectory_timeout_margin, self.arrival_timeout,
                self.arrival_position_tolerance,
                self.arrival_velocity_tolerance,
                self.arrival_stable_duration)
            return None
        except (RuntimeError, rospy.ROSException) as error:
            rospy.logerr('[INITIAL_DISCOVERY] motion initialization failed: '
                         '%s', error)
            return 'motion_initialization_failed:' + str(error)

    def build_trajectory_goal(self, trajectory):
        goal = FollowJointTrajectoryGoal()
        goal.trajectory = trajectory
        goal.trajectory.header.stamp = rospy.Time.now() + rospy.Duration(
            self.trajectory_start_delay)
        return goal

    def build_ready_goal(self, target, motion_duration):
        trajectory = JointTrajectory()
        trajectory.joint_names = list(self.joint_names)
        point = JointTrajectoryPoint()
        point.positions = list(target)
        point.time_from_start = rospy.Duration(motion_duration)
        trajectory.points = [point]
        return self.build_trajectory_goal(trajectory)

    def move_view(self, view):
        result = self.motion_executor.move(view['positions'])
        record = {
            'view': view['name'],
            'success': result.success,
            'detail': result.detail,
            'duration': result.duration,
            'planned_duration': result.planned_duration,
            'arrival_max_error': result.max_error,
        }
        with self.lock:
            self.motion_history.append(record)
            self.last_motion = record
        if result.success:
            rospy.loginfo('[INITIAL_DISCOVERY] trajectory view=%s '
                          'duration=%.3f error=%.5f', view['name'],
                          result.duration, result.max_error)
        else:
            rospy.logerr('[INITIAL_DISCOVERY] trajectory view=%s failed: %s',
                         view['name'], result.detail)
        return result

    def publish_result(self, result):
        message = PoseStamped()
        message.header.stamp = rospy.Time.from_sec(result.stamp)
        message.header.frame_id = self.output_frame
        message.pose.position.x = result.x
        message.pose.position.y = result.y
        message.pose.position.z = result.z
        quaternion = transformations.quaternion_from_euler(0.0, 0.0,
                                                            result.yaw)
        (message.pose.orientation.x, message.pose.orientation.y,
         message.pose.orientation.z, message.pose.orientation.w) = quaternion
        self.pose_pub.publish(message)
        marker = Marker()
        marker.header = message.header
        marker.ns = 'initial_brick_discovery'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = message.pose
        marker.scale.x = self.brick_geometry.top_length
        marker.scale.y = self.brick_geometry.top_width
        marker.scale.z = self.brick_geometry.vertical_height
        marker.color.r = 0.1
        marker.color.g = 0.7
        marker.color.b = 1.0
        marker.color.a = 0.65
        self.marker_pub.publish(marker)
        rospy.loginfo('[INITIAL_DISCOVERY] accepted odom pose x=%.3f y=%.3f '
                      'yaw=%.3f points=%d', result.x, result.y, result.yaw,
                      result.min_points)

    def reject(self, detail):
        with self.lock:
            self.active_view = False
            changed = self.machine.fail(detail)
        if changed:
            self.zero_pub.publish(Twist())
            self.publish_status(force=True)

    def status_payload(self):
        with self.lock:
            result = self.accepted_result
            return {
                'state': self.machine.state,
                'scenario_id': self.scenario_id,
                'detail': self.machine.detail,
                'view': self.machine.current_view,
                'view_index': self.machine.index,
                'elapsed': None if self.started_wall is None else
                time.time() - self.started_wall,
                'sample_count': len(self.samples),
                'min_points': None if result is None else result.min_points,
                'xy_spread': None if result is None else result.xy_spread,
                'z_spread': None if result is None else result.z_spread,
                'yaw_spread': None if result is None else result.yaw_spread,
                'border_rejections': self.border_rejections,
                'last_motion': self.last_motion,
                'ready_motion': self.ready_motion,
                'motion_history': list(self.motion_history),
                'output_frame': self.output_frame,
                'stamp': rospy.Time.now().to_sec(),
            }

    def publish_status(self, force=False):
        payload = self.status_payload()
        encoded = json.dumps(payload, sort_keys=True)
        if force or encoded != self.last_status:
            self.status_pub.publish(String(data=encoded))
            rospy.loginfo('[INITIAL_DISCOVERY] %s', encoded)
            self.last_status = encoded

    def shutdown(self):
        self.zero_pub.publish(Twist())
        if self.arm_client is not None:
            self.arm_client.cancel_all_goals()
        if self.move_group is not None:
            self.move_group.stop()


if __name__ == '__main__':
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node('initial_discovery')
    try:
        InitialDiscoveryNode()
        rospy.spin()
    finally:
        moveit_commander.roscpp_shutdown()
