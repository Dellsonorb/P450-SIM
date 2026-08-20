#!/usr/bin/env python3
"""Convert the existing simulated Mid360 custom message to PointCloud2."""

import json

import numpy as np
import rospy
from prometheus_msgs.msg import LivoxCustomMsg
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from aerial_traversability.validation import (
    finite_nonzero_points,
    normalize_frame,
    validate_frame,
    validate_stamp,
)


class LivoxCustomToPointCloud2Node:
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/uav1/livox/lidar")
        self.output_topic = rospy.get_param("~output_topic", "/m5/aerial_points")
        self.expected_frame = rospy.get_param("~expected_frame", "uav1/lidar_link")
        self.minimum_range = float(rospy.get_param("~minimum_range", 0.1))
        self.max_age = float(rospy.get_param("~max_age", 0.5))
        self.future_tolerance = float(rospy.get_param("~future_tolerance", 0.05))
        self.publisher = rospy.Publisher(
            self.output_topic, PointCloud2, queue_size=2
        )
        self.status_publisher = rospy.Publisher(
            "/m5/adapter_status", String, queue_size=1, latch=True
        )
        rospy.Subscriber(
            self.input_topic,
            LivoxCustomMsg,
            self._callback,
            queue_size=2,
            buff_size=8 * 1024 * 1024,
        )
        self._publish_status("WAITING_FOR_CLOUD", "startup")

    def _publish_status(self, state, reason, message=None, output_count=0):
        payload = {
            "state": state,
            "reason": reason,
            "input_topic": self.input_topic,
            "output_topic": self.output_topic,
            "output_type": "sensor_msgs/PointCloud2",
            "received_ros_time": rospy.get_time(),
            "output_count": int(output_count),
        }
        if message is not None:
            payload.update(
                {
                    "source_stamp": message.header.stamp.to_sec(),
                    "source_seq": int(message.header.seq),
                    "source_frame": normalize_frame(message.header.frame_id),
                    "declared_point_count": int(message.point_num),
                    "received_point_count": len(message.points),
                }
            )
        self.status_publisher.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _callback(self, message):
        frame_state = validate_frame(message.header.frame_id, self.expected_frame)
        if frame_state != "VALID":
            self._publish_status("REJECTED", frame_state, message)
            return
        time_state = validate_stamp(
            rospy.Time.now().to_sec(),
            message.header.stamp.to_sec(),
            self.max_age,
            self.future_tolerance,
        )
        if time_state != "VALID":
            self._publish_status("REJECTED", time_state, message)
            return
        xyz = np.asarray(
            [(point.x, point.y, point.z) for point in message.points],
            dtype=np.float64,
        ).reshape((-1, 3))
        filtered = finite_nonzero_points(xyz, self.minimum_range)
        if filtered.shape[0] == 0:
            self._publish_status("REJECTED", "NO_VALID_POINTS", message)
            return
        output = point_cloud2.create_cloud_xyz32(message.header, filtered.tolist())
        output.header = message.header
        self.publisher.publish(output)
        self._publish_status("PUBLISHED", "VALID", message, filtered.shape[0])


if __name__ == "__main__":
    rospy.init_node("m5_livox_custom_to_pointcloud2")
    LivoxCustomToPointCloud2Node()
    rospy.spin()
