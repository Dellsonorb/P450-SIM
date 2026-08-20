#!/usr/bin/env python3
"""Publish a required audited world->map->odom static calibration."""

import json

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String

from aerial_ground_bridge.calibration import load_calibration


def main():
    rospy.init_node("aerial_ground_calibration")
    calibration_file = rospy.get_param("~calibration_file")
    calibration = load_calibration(calibration_file)
    stamp = rospy.Time.now()
    messages = []
    for transform in calibration.transforms:
        message = TransformStamped()
        message.header.stamp = stamp
        message.header.frame_id = transform.parent
        message.child_frame_id = transform.child
        translation = message.transform.translation
        translation.x, translation.y, translation.z = transform.translation
        rotation = message.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = transform.rotation
        messages.append(message)
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(messages)
    audit = rospy.Publisher(
        "/ground_pick/aerial_bridge/calibration_status", String,
        queue_size=1, latch=True,
    )
    audit.publish(String(data=json.dumps({
        "state": "CALIBRATION_PUBLISHED",
        "calibration_id": calibration.calibration_id,
        "calibration_source": calibration.calibration_source,
        "valid_for": calibration.valid_for,
        "calibration_file": calibration_file,
        "chain": [
            "{}->{}".format(item.parent, item.child)
            for item in calibration.transforms
        ],
    }, sort_keys=True)))
    rospy.loginfo("[aerial_ground_bridge] published calibration %s",
                  calibration.calibration_id)
    rospy.spin()


if __name__ == "__main__":
    main()
