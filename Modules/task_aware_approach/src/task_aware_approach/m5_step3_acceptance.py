"""Pure, fail-closed acceptance checks for the directed M5 Step 3 smoke."""

import math


MIN_FREE_GAIN_CELLS = 18
FREE_REWARD = 0.05
UNKNOWN_PENALTY = 0.10


def _finite(value):
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _selected_document(terminal, candidates):
    selected = terminal.get("selected_candidate")
    if isinstance(selected, dict):
        return selected
    matches = [item for item in candidates if item.get("id") == selected]
    return matches[0] if len(matches) == 1 else None


def evaluate_step3(result, audit, expected_viewpoints):
    """Return an auditable decision without mutating runtime artifacts."""
    failures = []
    expected = list(expected_viewpoints)
    if len(expected) != 3 or len(set(expected)) != 3:
        failures.append("EXPECTED_VIEWPOINT_SCHEMA_INVALID")

    sequence = result.get("viewpoint_sequence_status") or {}
    if not (
            sequence.get("ready") is True and
            sequence.get("viewpoint_ids") == expected and
            sequence.get("completed_viewpoints") == expected and
            sequence.get("active_viewpoint") == (expected[-1] if expected else None)):
        failures.append("VIEWPOINT_SEQUENCE_INCOMPLETE")
    try:
        generation = int(sequence.get("generation", 0))
    except (TypeError, ValueError):
        generation = 0
    if generation <= 0:
        failures.append("MISSION_GENERATION_INVALID")

    snapshots = audit.get("view_snapshots") or {}
    missing = [item for item in expected if item not in snapshots]
    if missing:
        failures.append("VIEW_SNAPSHOT_MISSING")
    first = snapshots.get(expected[0], {}) if expected else {}
    final = snapshots.get(expected[-1], {}) if expected else {}
    geometry_keys = ("width", "height", "resolution", "origin")
    if first and final and any(first.get(key) != final.get(key)
                               for key in geometry_keys):
        failures.append("TASK_GRID_CHANGED_BETWEEN_VIEWS")

    first_free = int(first.get("free_count", 0) or 0)
    final_free = int(final.get("free_count", 0) or 0)
    free_gain = final_free - first_free
    if free_gain < MIN_FREE_GAIN_CELLS:
        failures.append("FREE_COVERAGE_DID_NOT_INCREASE")
    first_free_indices = set(first.get("free_indices") or [])
    final_free_indices = set(final.get("free_indices") or [])
    first_occupied = set(first.get("occupied_indices") or [])
    final_occupied = set(final.get("occupied_indices") or [])
    first_unknown_to_final_free = len(
        final_free_indices - first_free_indices - first_occupied)
    if first_unknown_to_final_free < MIN_FREE_GAIN_CELLS:
        failures.append("UNKNOWN_COVERAGE_DID_NOT_BECOME_OBSERVED_FREE")
    occupied_preserved = first_occupied.issubset(final_occupied)
    if not occupied_preserved:
        failures.append("OCCUPIED_EVIDENCE_ERASED")

    for identifier in expected:
        snapshot = snapshots.get(identifier, {})
        status = snapshot.get("status") or {}
        try:
            snapshot_generation = int(status.get("mission_generation", 0))
        except (TypeError, ValueError):
            snapshot_generation = 0
        if snapshot_generation != generation:
            failures.append("MISSION_GENERATION_MISMATCH")
            break
        if int(status.get("free_without_ground_evidence_count", -1)) != 0:
            failures.append("FALSE_FREE_EVIDENCE")
            break

    terminal = audit.get("terminal_feasibility") or {}
    candidates = terminal.get("candidates") or []
    selected = _selected_document(terminal, candidates)
    if terminal.get("state") != "SELECTED" or selected is None:
        failures.append("M4_CANDIDATE_NOT_SELECTED")
        selected = {}
    aerial = selected.get("aerial") or {}
    free_count = int(aerial.get("free_cell_count", 0) or 0)
    free_ratio = float(aerial.get("free_ratio", 0.0) or 0.0)
    unknown_ratio = float(aerial.get("unknown_ratio", 0.0) or 0.0)
    adjustment = aerial.get(
        "aerial_adjustment", selected.get("aerial_adjustment"))
    free_reward_component = -FREE_REWARD * free_ratio
    unknown_risk_component = UNKNOWN_PENALTY * unknown_ratio
    if free_count <= 0 or free_ratio <= 0.0:
        failures.append("SELECTED_PATH_HAS_NO_OBSERVED_FREE")
    if (aerial.get("state") != "VALID" or aerial.get("hard_reject") is True or
            not _finite(adjustment)):
        failures.append("SELECTED_AERIAL_EVIDENCE_INVALID")
    elif abs(float(adjustment) - (
            free_reward_component + unknown_risk_component)) > 1e-9:
        failures.append("AERIAL_ADJUSTMENT_SEMANTICS_MISMATCH")

    feasible = [item for item in candidates
                if item.get("feasible") is True and
                _finite(item.get("base_score")) and
                _finite(item.get("final_score"))]
    base_best = min(feasible, key=lambda item: float(item["base_score"])) \
        if feasible else None
    final_best = min(feasible, key=lambda item: float(item["final_score"])) \
        if feasible else None
    selected_id = selected.get("id")
    if final_best is None or final_best.get("id") != selected_id:
        failures.append("SELECTED_CANDIDATE_NOT_FINAL_SCORE_MINIMUM")
    ranking_changed = bool(
        base_best is not None and final_best is not None and
        base_best.get("id") != final_best.get("id"))
    base_aerial = (base_best or {}).get("aerial") or {}
    observed_free_direction = bool(
        ranking_changed and
        float(aerial.get("free_ratio", 0.0) or 0.0) >
        float(base_aerial.get("free_ratio", 0.0) or 0.0) and
        _finite(selected.get("aerial_adjustment")) and
        _finite((base_best or {}).get("aerial_adjustment")) and
        float(selected["aerial_adjustment"]) <
        float(base_best["aerial_adjustment"]))

    fixed_fields = (
        "navigation_success", "refine_success", "planning_success",
        "grasp_success", "end_to_end_success",
    )
    for field in fixed_fields:
        if result.get(field) is not True:
            failures.append(field.upper())
    if result.get("infrastructure_complete") is not True:
        failures.append("INFRASTRUCTURE_INCOMPLETE")
    if int(result.get("forwarded_count", 0) or 0) != 1 or \
            int(result.get("coarse_publish_count", 0) or 0) != 1:
        failures.append("COARSE_ONE_SHOT_CONTRACT_FAILED")
    if not _finite(result.get("brick_lift")) or \
            float(result.get("brick_lift", 0.0)) < 0.10:
        failures.append("BRICK_LIFT_BELOW_0_10_M")
    if int(audit.get("matched_pair_count", 0) or 0) <= 0:
        failures.append("EXACT_MAP_STATUS_PAIR_MISSING")

    failures = list(dict.fromkeys(failures))
    return {
        "accepted": not failures,
        "failures": failures,
        "coverage": {
            "first_free_count": first_free,
            "final_free_count": final_free,
            "free_gain_cells": free_gain,
            "first_unknown_to_final_free_cells": (
                first_unknown_to_final_free),
            "minimum_free_gain_cells": MIN_FREE_GAIN_CELLS,
            "first_occupied_count": len(first_occupied),
            "final_occupied_count": len(final_occupied),
            "occupied_preserved": occupied_preserved,
        },
        "selected": {
            "id": selected_id,
            "free_cell_count": free_count,
            "free_ratio": free_ratio,
            "unknown_ratio": unknown_ratio,
            "free_reward_component": free_reward_component,
            "unknown_risk_component": unknown_risk_component,
            "aerial_adjustment": adjustment,
        },
        "ranking": {
            "base_best": None if base_best is None else base_best.get("id"),
            "final_best": None if final_best is None else final_best.get("id"),
            "changed": ranking_changed,
            "observed_free_direction": observed_free_direction,
        },
    }
