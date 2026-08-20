"""Pure readiness predicate for the M3 Ground discovery launch wrapper."""

import math


REQUIRED_CONTROLLERS = (
    "joint_state_controller",
    "arm_controller",
    "gripper_controller",
)


def required_controllers_running(controllers):
    return all(controllers.get(name) == "running"
               for name in REQUIRED_CONTROLLERS)


def valid_joint_sample(required_names, names, positions, velocities):
    """Require one complete finite measured state before trajectory handoff."""
    values = dict(zip(names, zip(positions, velocities))) \
        if len(names) == len(positions) == len(velocities) else {}
    return (all(name in values for name in required_names) and
            all(math.isfinite(float(value))
                for name in required_names for value in values[name]))


def ordered_joint_positions(required_names, names, positions, velocities):
    """Return one finite measured configuration in controller joint order."""
    if not valid_joint_sample(required_names, names, positions, velocities):
        raise ValueError("joint sample is incomplete or non-finite")
    by_name = dict(zip(names, positions))
    return tuple(float(by_name[name]) for name in required_names)
