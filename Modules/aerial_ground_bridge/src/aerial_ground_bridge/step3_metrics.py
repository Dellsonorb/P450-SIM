"""Hard acceptance rules for the complete M2 Step 3 task."""

import math


EXPECTED_STATE_HISTORY = (
    "WAIT_RUNTIME", "AERIAL_ACQUIRE", "NAVIGATING", "STABLE_STOP",
    "REFINING", "MANIPULATION_HANDOFF", "PICKING", "LANDING", "SUCCESS",
)


def _finite_maximum(value, maximum):
    try:
        converted = abs(float(value))
    except (TypeError, ValueError):
        return False
    return math.isfinite(converted) and converted <= float(maximum)


def _finite_minimum(value, minimum):
    try:
        converted = float(value)
        threshold = float(minimum)
    except (TypeError, ValueError):
        return False
    return (math.isfinite(converted) and math.isfinite(threshold)
            and converted >= threshold)


def _ordered_contains(history, required):
    iterator = iter(history or [])
    return all(any(item == wanted for item in iterator) for wanted in required)


def step3_acceptance_passed(result, minimum_lift):
    """Require every frozen stage, safety gate, and terminal condition."""
    minimum_lift = float(minimum_lift)
    if not math.isfinite(minimum_lift) or minimum_lift <= 0.0:
        raise ValueError("minimum lift must be positive and finite")
    navigation = result.get("navigation_error") or {}
    drift = result.get("bunker_manipulation_drift") or {}
    final_bunker = (result.get("final_models") or {}).get("bunker") or {}
    final_command = result.get("final_command") or ()
    final_odom = result.get("final_odom_twist") or ()
    return bool(
        result.get("terminal_state") == "SUCCESS"
        and not result.get("failure")
        and tuple(result.get("state_history", ())) == EXPECTED_STATE_HISTORY
        and result.get("source_keys_match") is True
        and result.get("measurement_stamp_preserved") is True
        and _finite_maximum(result.get("tf_position_error"), 1e-5)
        and _finite_maximum(result.get("tf_yaw_error"), 1e-5)
        and result.get("relay_forwarded_count") == 1
        and result.get("relay_ignored_count", 0) >= 1
        and _ordered_contains(result.get("preflight_history"), (
            "MISSION_STARTED", "SAMPLING_RELEASED"))
        and _ordered_contains(result.get("approach_history"), (
            "APPROACH_GENERATED", "NAVIGATING", "ARRIVED"))
        and _finite_maximum(navigation.get("xy"), 0.08)
        and _finite_maximum(navigation.get("yaw"), 0.08)
        and result.get("stable_stop") is True
        and _finite_maximum(1.0, result.get("stable_stop_duration", 0.0))
        and result.get("stable_stop_duration", 0.0) >= 1.0
        and _finite_maximum(result.get("navigation_joint_max_abs"), 0.05)
        and _finite_minimum(
            result.get("p450_ground_minimum_clearance"), 1.80)
        and _finite_minimum(
            result.get("p450_ground_clearance_xy"),
            result.get("p450_ground_minimum_clearance"))
        and result.get("aerial_rgb_frames", 0) > 0
        and result.get("aerial_depth_frames", 0) > 0
        and result.get("ground_rgb_frames", 0) > 0
        and result.get("ground_depth_frames", 0) > 0
        and result.get("ground_camera_info_valid") is True
        and result.get("ground_point_count", 0) > 0
        and result.get("observation_reached") is True
        and _ordered_contains(result.get("controller_handoff_history"), (
            "STOPPING_CONTROLLERS", "PREPOSITION_OBSERVATION",
            "OBSERVATION_READY", "DELETE_NAVIGATION_MODEL",
            "SPAWN_FIXED_MODEL", "PREPOSITION_MANIPULATION",
            "STARTING_CONTROLLERS", "EXECUTE_OBSERVATION_TRAJECTORY",
            "MANIPULATION_READY"))
        and (result.get("controller_handoff_status") or {}).get("state")
        == "MANIPULATION_READY"
        and result.get("controllers_ready") is True
        and result.get("official_pose_count") == 1
        and result.get("official_pose_valid") is True
        and result.get("refine_pose_is_new") is True
        and all(result.get(name) is True for name in (
            "refine_success", "planning_success", "grasp_success",
            "manipulation_success", "physical_lift_success"))
        and float(result.get("lift_distance", 0.0)) >= minimum_lift
        and _finite_maximum(drift.get("xy"), 0.005)
        and _finite_maximum(drift.get("yaw"), 0.01)
        and _finite_maximum(final_bunker.get("linear_speed"), 0.01)
        and _finite_maximum(final_bunker.get("angular_speed"), 0.02)
        and len(final_command) == 2
        and _finite_maximum(final_command[0], 0.01)
        and _finite_maximum(final_command[1], 0.02)
        and len(final_odom) == 2
        and _finite_maximum(final_odom[0], 0.01)
        and _finite_maximum(final_odom[1], 0.02)
        and result.get("p450_ever_armed") is True
        and result.get("p450_final_armed") is False
        and result.get("p450_landed") is True
        and result.get("land_command_count", 0) >= 2
    )
