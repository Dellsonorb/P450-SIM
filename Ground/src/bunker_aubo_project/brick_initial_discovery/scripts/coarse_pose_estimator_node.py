#!/usr/bin/env python
from __future__ import division

import math

import numpy as np
import rospy
import tf.transformations as transformations
import tf2_ros
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker

from brick_initial_discovery.coarse_estimation import estimate_coarse_box
from brick_rgbd_perception.brick_geometry import oriented_brick_geometry


class CoarsePoseEstimatorNode(object):
    def __init__(self):
        self.target_frame = rospy.get_param('~target_frame',
                                             'aubo_i5_base_link')
        self.length = float(rospy.get_param('~brick_length', 0.240))
        self.width = float(rospy.get_param('~brick_width', 0.115))
        self.height = float(rospy.get_param('~brick_height', 0.053))
        self.orientation_mode = rospy.get_param(
            '~brick_orientation_mode', 'flat')
        self.geometry = oriented_brick_geometry(
            self.length, self.width, self.height, self.orientation_mode)
        self.parameters = {
            'top_surface_tolerance': rospy.get_param(
                '~top_surface_tolerance', 0.015),
            'min_points': rospy.get_param('~min_cloud_points', 250),
            'min_top_points': rospy.get_param('~min_top_points', 50),
            'min_pca_ratio': rospy.get_param('~min_pca_ratio', 1.10),
            'min_length_coverage': rospy.get_param(
                '~min_length_coverage', 0.45),
            'min_width_coverage': rospy.get_param(
                '~min_width_coverage', 0.35),
            'max_dimension_ratio': rospy.get_param(
                '~max_dimension_ratio', 1.80),
        }
        self.tf_timeout = float(rospy.get_param('~tf_timeout', 0.15))
        self.tf_buffer = tf2_ros.Buffer(rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.pose_pub = rospy.Publisher('~pose_debug', PoseStamped,
                                        queue_size=1)
        self.marker_pub = rospy.Publisher('~marker', Marker, queue_size=1)
        self.quality_pub = rospy.Publisher('~quality', Vector3Stamped,
                                           queue_size=1)
        rospy.Subscriber(rospy.get_param(
            '~cloud_topic', '/brick_rgbd_perception/points'), PointCloud2,
            self.callback, queue_size=2)

    @staticmethod
    def cloud_xyz(message):
        fields = dict((field.name, field) for field in message.fields)
        xyz = [fields.get(name) for name in ('x', 'y', 'z')]
        if (any(field is None for field in xyz) or
                [field.offset for field in xyz] != [0, 4, 8] or
                any(field.datatype != PointField.FLOAT32 or field.count != 1
                    for field in xyz)):
            raise ValueError('expected contiguous x/y/z float32 fields')
        if (message.height != 1 or message.point_step < 12 or
                message.row_step != message.point_step * message.width):
            raise ValueError('expected tightly packed unorganized cloud')
        dtype = '>f4' if message.is_bigendian else '<f4'
        values = np.frombuffer(message.data, dtype=dtype)
        columns = message.point_step // 4
        if columns < 3 or values.size % columns:
            raise ValueError('inconsistent PointCloud2 data')
        return values.reshape((-1, columns))[:, :3].astype(np.float64)

    @staticmethod
    def matrix(transform):
        translation = transformations.translation_matrix((
            transform.translation.x, transform.translation.y,
            transform.translation.z))
        rotation = transformations.quaternion_matrix((
            transform.rotation.x, transform.rotation.y,
            transform.rotation.z, transform.rotation.w))
        return np.dot(translation, rotation)

    def callback(self, cloud):
        try:
            if cloud.width * cloud.height < self.parameters['min_points']:
                raise ValueError('not enough points')
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, cloud.header.frame_id, cloud.header.stamp,
                rospy.Duration(self.tf_timeout)).transform
            source = self.cloud_xyz(cloud)
            homogeneous = np.column_stack((source, np.ones(source.shape[0])))
            target = np.dot(self.matrix(transform), homogeneous.T).T[:, :3]
            result = estimate_coarse_box(
                target, self.geometry.top_length, self.geometry.top_width,
                self.geometry.vertical_height,
                **self.parameters)
        except (ValueError, tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            rospy.logwarn_throttle(2.0,
                                   '[COARSE_ESTIMATOR] rejected: %s', error)
            return
        pose = PoseStamped()
        pose.header = cloud.header
        pose.header.frame_id = self.target_frame
        pose.pose.position.x = result.x
        pose.pose.position.y = result.y
        pose.pose.position.z = result.z
        quaternion = transformations.quaternion_from_euler(0.0, 0.0,
                                                            result.yaw)
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = quaternion
        quality = Vector3Stamped()
        quality.header = pose.header
        quality.vector.x = result.length_coverage
        quality.vector.y = result.width_coverage
        quality.vector.z = result.top_points
        # Publish quality first so the paired pose callback cannot outrun it.
        self.quality_pub.publish(quality)
        self.pose_pub.publish(pose)
        marker = Marker()
        marker.header = pose.header
        marker.ns = 'coarse_brick_pose'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = pose.pose
        marker.scale.x = self.geometry.top_length
        marker.scale.y = self.geometry.top_width
        marker.scale.z = self.geometry.vertical_height
        marker.color.r = 1.0
        marker.color.g = 0.75
        marker.color.b = 0.05
        marker.color.a = 0.45
        self.marker_pub.publish(marker)
        rospy.loginfo_throttle(
            2.0, '[COARSE_ESTIMATOR] points=%d coverage=(%.2f,%.2f) '
            'xyz=(%.3f,%.3f,%.3f) yaw=%.3f', cloud.width * cloud.height,
            result.length_coverage, result.width_coverage, result.x,
            result.y, result.z, result.yaw)


if __name__ == '__main__':
    rospy.init_node('coarse_pose_estimator')
    CoarsePoseEstimatorNode()
    rospy.spin()
