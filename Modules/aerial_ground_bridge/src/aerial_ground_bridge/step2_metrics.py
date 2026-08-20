"""Metrics and hard acceptance rules for the M2 Step 2 smoke."""

import math


def normalize_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def pose_error(actual, target):
    return {
        "xy": math.hypot(float(actual[0]) - float(target[0]),
                         float(actual[1]) - float(target[1])),
        "yaw": abs(normalize_angle(float(actual[2]) - float(target[2]))),
    }


def transform_planar_pose(pose, translation, transform_yaw):
    x, y, z, yaw = (float(value) for value in pose)
    tx, ty, tz = (float(value) for value in translation)
    cosine = math.cos(float(transform_yaw))
    sine = math.sin(float(transform_yaw))
    return (
        tx + cosine * x - sine * y,
        ty + sine * x + cosine * y,
        tz + z,
        normalize_angle(yaw + float(transform_yaw)),
    )


class StopWindow:
    def __init__(self, required_duration, linear_threshold,
                 angular_threshold, maximum_sample_gap):
        self.required_duration = float(required_duration)
        self.linear_threshold = float(linear_threshold)
        self.angular_threshold = float(angular_threshold)
        self.maximum_sample_gap = float(maximum_sample_gap)
        self.stable_started = None
        self.last_sample = None
        self.achieved_duration = 0.0

    def reset(self):
        self.stable_started = None
        self.last_sample = None
        self.achieved_duration = 0.0

    def observe(self, stamp, command_linear, command_angular,
                odom_linear, command_fresh, odom_fresh, odom_angular=0.0):
        stamp = float(stamp)
        stopped = bool(
            command_fresh and odom_fresh and
            abs(float(command_linear)) <= self.linear_threshold and
            abs(float(odom_linear)) <= self.linear_threshold and
            abs(float(command_angular)) <= self.angular_threshold and
            abs(float(odom_angular)) <= self.angular_threshold)
        gap = None if self.last_sample is None else stamp - self.last_sample
        if (not stopped or gap is not None and
                (gap < 0.0 or gap > self.maximum_sample_gap)):
            self.reset()
            if not stopped:
                return False
        if self.stable_started is None:
            self.stable_started = stamp
        self.last_sample = stamp
        self.achieved_duration = max(0.0, stamp - self.stable_started)
        return self.achieved_duration >= self.required_duration


def acceptance_passed(result, xy_tolerance, yaw_tolerance,
                      tf_tolerance, required_stop_duration):
    history = result.get("approach_status_history", [])
    required_states = ("APPROACH_GENERATED", "NAVIGATING", "ARRIVED")
    return bool(
        result.get("rgb_frames", 0) > 0 and
        result.get("depth_frames", 0) > 0 and
        result.get("source_keys_match") is True and
        result.get("measurement_stamp_preserved") is True and
        result.get("armed_before_measurement") is True and
        result.get("tf_position_error", float("inf")) <= tf_tolerance and
        result.get("tf_yaw_error", float("inf")) <= tf_tolerance and
        result.get("relay_forwarded_count") == 1 and
        result.get("relay_ignored_count", 0) >= 1 and
        all(state in history for state in required_states) and
        result.get("goal_xy_error", float("inf")) <= xy_tolerance and
        result.get("goal_yaw_error", float("inf")) <= yaw_tolerance and
        result.get("stable_stop") is True and
        result.get("stable_stop_duration", 0.0) >= required_stop_duration and
        not result.get("forbidden_nodes") and
        result.get("preflight_state") == "SAMPLING_RELEASED")
