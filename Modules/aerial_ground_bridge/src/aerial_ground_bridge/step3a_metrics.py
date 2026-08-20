"""Pure metrics and acceptance rules for the M2 Step 3A static smoke."""

import math


def _yaw_error(first, second):
    return abs(
        (float(first) - float(second) + math.pi) % (2.0 * math.pi) - math.pi)


def planar_pose_error(first, second):
    """Return XY and wrapped-yaw error for two ``(x, y, yaw)`` poses."""
    if len(first) != 3 or len(second) != 3:
        raise ValueError("planar poses must contain x, y and yaw")
    values = tuple(float(value) for value in tuple(first) + tuple(second))
    if not all(math.isfinite(value) for value in values):
        raise ValueError("planar poses must be finite")
    return {
        "xy": math.hypot(values[0] - values[3], values[1] - values[4]),
        "yaw": _yaw_error(values[2], values[5]),
    }


def static_base_safe(initial, final, linear_speed, angular_speed,
                     maximum_xy, maximum_yaw,
                     maximum_linear_speed, maximum_angular_speed):
    """Check fixed-base pose drift and final measured twist."""
    error = planar_pose_error(initial, final)
    speeds = (float(linear_speed), float(angular_speed))
    thresholds = (
        float(maximum_xy), float(maximum_yaw),
        float(maximum_linear_speed), float(maximum_angular_speed),
    )
    if not all(math.isfinite(value) for value in speeds + thresholds):
        return False
    if any(value < 0.0 for value in thresholds):
        raise ValueError("static-base thresholds must be non-negative")
    return (
        error["xy"] <= thresholds[0]
        and error["yaw"] <= thresholds[1]
        and abs(speeds[0]) <= thresholds[2]
        and abs(speeds[1]) <= thresholds[3]
    )


class ManipulationProgress(object):
    """Track the four frozen refine/pick milestones used for acceptance."""

    _EVENT_FIELDS = {
        "POSE_PUBLISHED": "refine_success",
        "PLAN_EXECUTING": "planning_success",
        "BRICK_ATTACHED": "grasp_success",
        "PICK_SUCCESS": "manipulation_success",
    }

    def __init__(self):
        self.refine_success = False
        self.planning_success = False
        self.grasp_success = False
        self.manipulation_success = False

    def observe(self, event):
        field = self._EVENT_FIELDS.get(event)
        if field:
            setattr(self, field, True)

    def as_dict(self):
        return {
            name: bool(getattr(self, name))
            for name in (
                "refine_success",
                "planning_success",
                "grasp_success",
                "manipulation_success",
            )
        }


def step3a_acceptance_passed(result, minimum_lift):
    """Return true only when every static manipulation criterion passed."""
    return (
        result.get("rgb_frames", 0) > 0
        and result.get("depth_frames", 0) > 0
        and result.get("camera_info_valid") is True
        and result.get("observation_reached") is True
        and result.get("controllers_ready") is True
        and result.get("official_pose_count") == 1
        and result.get("official_pose_frame") == "aubo_i5_base_link"
        and result.get("official_pose_valid") is True
        and all(result.get(name) is True for name in (
            "refine_success",
            "planning_success",
            "grasp_success",
            "manipulation_success",
            "physical_lift_success",
            "static_base_safe",
        ))
        and result.get("lift_distance", 0.0) >= float(minimum_lift)
        and result.get("forbidden_nodes") == []
    )
