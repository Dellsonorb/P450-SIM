#!/usr/bin/env python
from __future__ import division

import json
import math
import os
import threading
import time

import rospy
import tf.transformations as transformations
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


class TrialMonitor(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.scenario_id = rospy.get_param('~scenario_id')
        self.expect_success = bool(rospy.get_param('~expect_success'))
        self.result_file = rospy.get_param('~result_file')
        self.timeout = float(rospy.get_param('~timeout', 45.0))
        self.max_xy = float(rospy.get_param('~max_xy_error', 0.12))
        self.max_position = float(rospy.get_param(
            '~max_position_error', 0.14))
        self.max_yaw = float(rospy.get_param('~max_yaw_error', 0.26))
        self.status = None
        self.pose = None
        self.pose_count = 0
        self.get_state = rospy.ServiceProxy('/gazebo/get_model_state',
                                            GetModelState)
        rospy.Subscriber('/ground_pick/initial_discovery_status', String,
                         self.status_callback, queue_size=10)
        rospy.Subscriber('/ground_pick/known_brick_pose', PoseStamped,
                         self.pose_callback, queue_size=2)

    def status_callback(self, message):
        try:
            payload = json.loads(message.data)
        except ValueError:
            return
        with self.lock:
            self.status = payload

    def pose_callback(self, message):
        with self.lock:
            self.pose = message
            self.pose_count += 1

    @staticmethod
    def yaw(quaternion):
        return transformations.euler_from_quaternion((
            quaternion.x, quaternion.y, quaternion.z, quaternion.w))[2]

    @staticmethod
    def yaw_error(first, second):
        return abs(0.5 * math.atan2(math.sin(2.0 * (first - second)),
                                    math.cos(2.0 * (first - second))))

    def run(self):
        started = time.time()
        terminal = None
        while not rospy.is_shutdown() and time.time() - started < self.timeout:
            with self.lock:
                terminal = self.status
            if terminal is not None and terminal.get('state') in \
                    ('FOUND', 'REJECTED'):
                if terminal['state'] != 'FOUND' or self.pose is not None:
                    break
            rospy.rostime.wallsleep(0.05)
        with self.lock:
            status = dict(self.status or {})
            pose = self.pose
            pose_count = self.pose_count
        state = status.get('state', 'TIMEOUT')
        detected = state == 'FOUND' and pose is not None
        result = {
            'scenario_id': self.scenario_id,
            'expect_success': self.expect_success,
            'state': state,
            'detail': status.get('detail', 'monitor_timeout'),
            'view': status.get('view'),
            'view_index': status.get('view_index'),
            'point_count': status.get('min_points'),
            'xy_spread': status.get('xy_spread'),
            'z_spread': status.get('z_spread'),
            'yaw_spread': status.get('yaw_spread'),
            'border_rejections': status.get('border_rejections', 0),
            'ready_motion': status.get('ready_motion'),
            'motion_history': status.get('motion_history', []),
            'search_time': status.get('elapsed', time.time() - started),
            'detected': detected,
            'pose_count': pose_count,
            'output_frame': None if pose is None else pose.header.frame_id,
            'xy_error': None, 'z_error': None, 'position_error': None,
            'yaw_error': None,
        }
        if detected:
            try:
                rospy.wait_for_service('/gazebo/get_model_state', timeout=3.0)
                ground_truth = self.get_state('brick', 'world')
                if not ground_truth.success:
                    raise rospy.ServiceException(ground_truth.status_message)
                dx = pose.pose.position.x - ground_truth.pose.position.x
                dy = pose.pose.position.y - ground_truth.pose.position.y
                dz = pose.pose.position.z - ground_truth.pose.position.z
                result['xy_error'] = math.hypot(dx, dy)
                result['z_error'] = abs(dz)
                result['position_error'] = math.sqrt(dx * dx + dy * dy +
                                                     dz * dz)
                result['yaw_error'] = self.yaw_error(
                    self.yaw(pose.pose.orientation),
                    self.yaw(ground_truth.pose.orientation))
                result['estimated_pose'] = [pose.pose.position.x,
                                            pose.pose.position.y,
                                            pose.pose.position.z,
                                            self.yaw(pose.pose.orientation)]
                result['ground_truth_pose'] = [ground_truth.pose.position.x,
                                               ground_truth.pose.position.y,
                                               ground_truth.pose.position.z,
                                               self.yaw(ground_truth.pose.orientation)]
            except (rospy.ROSException, rospy.ServiceException) as error:
                result['detail'] = 'ground_truth_failed:' + str(error)
                detected = False
                result['detected'] = False
        if self.expect_success:
            result['passed'] = bool(
                detected and result['output_frame'] == 'odom' and
                result['xy_error'] <= self.max_xy and
                result['position_error'] <= self.max_position and
                result['yaw_error'] <= self.max_yaw)
        else:
            result['passed'] = bool(state == 'REJECTED' and pose is None and
                                    pose_count == 0)
        directory = os.path.dirname(self.result_file)
        if directory and not os.path.isdir(directory):
            os.makedirs(directory)
        with open(self.result_file, 'w') as stream:
            json.dump(result, stream, indent=2, sort_keys=True)
            stream.write('\n')
        rospy.loginfo('[INITIAL_DISCOVERY_TRIAL] %s',
                      json.dumps(result, sort_keys=True))
        rospy.signal_shutdown('trial complete')
        return result['passed']


if __name__ == '__main__':
    rospy.init_node('initial_discovery_trial_monitor')
    monitor = TrialMonitor()
    raise SystemExit(0 if monitor.run() else 1)
