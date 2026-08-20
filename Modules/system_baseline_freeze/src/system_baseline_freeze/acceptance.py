"""Pure acceptance checks for the final simulation baseline."""

import math


NO_SAFE_REASON = "NO_TASK_FEASIBLE_CANDIDATE"


def _finite_sequence(values, expected_length):
    if not isinstance(values, (list, tuple)) or len(values) != expected_length:
        return None
    parsed = []
    for value in values:
        value = float(value)
        if not math.isfinite(value):
            return None
        parsed.append(value)
    return parsed


def _zero_commands(trace, tolerance):
    if not isinstance(trace, list) or not trace:
        return False
    for sample in trace:
        if not isinstance(sample, dict):
            return False
        for field in ("raw_command", "gated_command"):
            command = _finite_sequence(sample.get(field), 2)
            if command is None or any(abs(value) > tolerance for value in command):
                return False
    return True


def _only_startup_arm_goals(audit):
    goals = audit.get("arm_goals")
    if not isinstance(goals, list):
        return False
    return all(
        isinstance(goal, dict) and
        str(goal.get("goal_id", "")).startswith("/baseline_startup_stow-")
        for goal in goals
    )


def safe_rejection_checks(result, m4_audit, command_tolerance=1e-9,
                          stop_linear_tolerance=0.01,
                          stop_angular_tolerance=0.02):
    """Audit that a no-safe-candidate result caused no downstream action.

    The pre-mission MoveIt startup-stow trajectory is allowed. No move_base
    goal, post-decision arm goal, approach/refine pose, nonzero navigation
    command or Ground manipulation is allowed.
    """
    status = result.get("ground_task_status") or {}
    terminal = m4_audit.get("terminal_feasibility") or {}
    final_command = _finite_sequence(result.get("final_cmd_vel"), 2)
    final_twist = _finite_sequence(result.get("final_odom_twist"), 2)
    move_goals = m4_audit.get("move_base_goals")
    move_goal_count = m4_audit.get("move_base_goal_count")
    return {
        "explicit_no_safe_candidate_rejection": (
            terminal.get("state") == "REJECTED" and
            terminal.get("reason") == NO_SAFE_REASON and
            terminal.get("selected_candidate") is None and
            status.get("state") == "FAILED" and
            status.get("failure_detail") == NO_SAFE_REASON),
        "no_navigation_goal": (
            move_goal_count == 0 and move_goals == []),
        "no_downstream_pose": (
            result.get("approach_pose") is None and
            result.get("refined_pose") is None and
            result.get("official_pose") is None),
        "zero_navigation_command_trace": _zero_commands(
            result.get("navigation_trace"), command_tolerance),
        "no_ground_manipulation": (
            status.get("pick_started") is False and
            status.get("fresh_pose_after_stop") is False and
            status.get("planning_success") is False and
            status.get("grasp_success") is False and
            result.get("navigation_success") is False and
            result.get("refine_success") is False and
            result.get("planning_success") is False and
            result.get("grasp_success") is False),
        "no_post_decision_arm_goal": _only_startup_arm_goals(m4_audit),
        "terminal_zero_speed": (
            final_command is not None and
            all(abs(value) <= command_tolerance for value in final_command) and
            final_twist is not None and
            abs(final_twist[0]) <= stop_linear_tolerance and
            abs(final_twist[1]) <= stop_angular_tolerance),
    }
