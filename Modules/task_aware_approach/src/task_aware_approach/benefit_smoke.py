"""Strict paired M4.1 directional-benefit decision logic."""


SCENARIO_ROLES = {
    "clear_nominal": "nominal",
    "blocked_upper_alt_feasible": "benefit",
    "blocked_lower_alt_feasible": "benefit",
    "no_task_feasible": "no_solution",
}
MODES = ("pose_only", "task_aware")


class BenefitEvidenceError(ValueError):
    pass


def _pair_trials(trials):
    pairs = {}
    for trial in trials:
        scenario_id = trial.get("scenario_id")
        mode = trial.get("approach_mode")
        if scenario_id not in SCENARIO_ROLES or mode not in MODES:
            raise BenefitEvidenceError("unexpected scenario or mode")
        key = (scenario_id, mode)
        if key in pairs:
            raise BenefitEvidenceError("duplicate paired trial")
        pairs[key] = trial
    expected = {(scenario_id, mode) for scenario_id in SCENARIO_ROLES
                for mode in MODES}
    if set(pairs) != expected:
        raise BenefitEvidenceError("paired trial set is incomplete")
    return pairs


def _common_contract(left, right):
    for field in (
            "scenario_hash", "m4_algorithm_git_head",
            "frozen_parameter_sha256", "common_downstream_source_hash",
            "p450_source_hash"):
        if not left.get(field) or left.get(field) != right.get(field):
            return False
    return bool(left.get("accepted") and right.get("accepted") and
                left.get("initial_detection_success") and
                right.get("initial_detection_success"))


def evaluate_benefit(trials):
    """Evaluate only the predeclared directional claims; no statistics."""
    indexed = _pair_trials(trials)
    pair_results = []
    converted = 0
    nominal_no_regression = False
    no_solution_safe = False
    contracts_match = True
    for scenario_id, role in SCENARIO_ROLES.items():
        baseline = indexed[(scenario_id, "pose_only")]
        task_aware = indexed[(scenario_id, "task_aware")]
        common = _common_contract(baseline, task_aware)
        contracts_match = contracts_match and common
        converted_here = bool(
            role == "benefit" and common and
            baseline.get("navigation_success") is False and
            baseline.get("end_to_end_success") is False and
            task_aware.get("navigation_success") is True and
            task_aware.get("refine_success") is True and
            task_aware.get("grasp_success") is True and
            task_aware.get("end_to_end_success") is True)
        converted += int(converted_here)
        if role == "nominal":
            nominal_no_regression = bool(
                common and baseline.get("end_to_end_success") is True and
                task_aware.get("end_to_end_success") is True)
        if role == "no_solution":
            no_solution_safe = bool(
                common and baseline.get("safe_reject") is True and
                task_aware.get("safe_reject") is True and
                baseline.get("navigation_success") is False and
                task_aware.get("navigation_success") is False)
        pair_results.append({
            "scenario_id": scenario_id,
            "role": role,
            "common_contract": common,
            "pose_only_selected_candidate": baseline.get(
                "selected_candidate"),
            "task_aware_selected_candidate": task_aware.get(
                "selected_candidate"),
            "pose_only_end_to_end_success": baseline.get(
                "end_to_end_success"),
            "task_aware_end_to_end_success": task_aware.get(
                "end_to_end_success"),
            "converted": converted_here,
        })
    directional = bool(
        contracts_match and converted == 2 and nominal_no_regression and
        no_solution_safe)
    return {
        "state": "DIRECTIONAL_BENEFIT" if directional else "NOT_DEMONSTRATED",
        "directional_benefit": directional,
        "converted_scenario_count": converted,
        "required_conversion_count": 2,
        "nominal_no_regression": nominal_no_regression,
        "no_solution_safe": no_solution_safe,
        "paired_contracts_match": contracts_match,
        "pairs": pair_results,
    }
