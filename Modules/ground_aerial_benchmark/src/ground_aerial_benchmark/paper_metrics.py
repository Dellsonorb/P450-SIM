"""Fail-closed aggregation for the paired M3.1 O/T benchmark."""

from collections import Counter
import math

from ground_aerial_benchmark.metrics import REQUIRED_FIELDS, _statistics
from ground_aerial_benchmark.paper_scenarios import (
    CONDITIONS,
    canonical_paper_scenario_hash,
)


class PaperMetricError(ValueError):
    pass


def _rate(rows, key):
    return sum(bool(row[key]) for row in rows) / float(len(rows))


def _conditional(rows, numerator, denominator):
    denominator_count = sum(bool(row[denominator]) for row in rows)
    numerator_count = sum(
        bool(row[numerator]) and bool(row[denominator]) for row in rows)
    return {
        "numerator": numerator_count,
        "denominator": denominator_count,
        "rate": (numerator_count / float(denominator_count)
                 if denominator_count else None),
    }


def _group(rows):
    coarse_errors = {}
    refine_errors = {}
    for name in ("xy", "z", "position", "yaw"):
        coarse_errors[name] = _statistics(
            row["coarse_pose_error"].get(name)
            for row in rows if isinstance(row["coarse_pose_error"], dict))
        refine_errors[name] = _statistics(
            row["ground_refine_pose_error"].get(name)
            for row in rows
            if isinstance(row["ground_refine_pose_error"], dict))
    navigation_errors = {
        name: _statistics(
            row["navigation_error"].get(name)
            for row in rows if isinstance(row["navigation_error"], dict))
        for name in ("xy", "yaw")
    }
    return {
        "trial_count": len(rows),
        "initial_detection_rate": _rate(rows, "initial_detection_success"),
        "approach_rate": _rate(rows, "approach_success"),
        "navigation_rate": _rate(rows, "navigation_success"),
        "refine_rate": _rate(rows, "refine_success"),
        "planning_rate": _rate(rows, "planning_success"),
        "grasp_rate": _rate(rows, "grasp_success"),
        "end_to_end_rate": _rate(rows, "end_to_end_success"),
        "navigation_given_valid_coarse": _conditional(
            rows, "navigation_success", "initial_detection_success"),
        "grasp_given_successful_refine": _conditional(
            rows, "grasp_success", "refine_success"),
        "coarse_pose_error": coarse_errors,
        "ground_refine_pose_error": refine_errors,
        "navigation_error": navigation_errors,
        "coarse_perception_time": _statistics(
            row["coarse_perception_time"] for row in rows),
        "total_task_time": _statistics(row["total_task_time"] for row in rows),
        "p450_flight_time": _statistics(row["p450_flight_time"] for row in rows),
        "p450_flight_distance": _statistics(
            row["p450_flight_distance"] for row in rows),
    }


def _validate_stage_order(row):
    ordered = (
        "initial_detection_success", "approach_success",
        "navigation_success", "refine_success", "planning_success",
        "grasp_success", "end_to_end_success",
    )
    reached_failure = False
    for field in ordered:
        value = bool(row[field])
        if value and reached_failure:
            raise PaperMetricError("stage order is inconsistent")
        if not value:
            reached_failure = True
    if row["end_to_end_success"]:
        lift = row["brick_lift"]
        if (lift is None or not math.isfinite(float(lift)) or
                float(lift) < 0.10):
            raise PaperMetricError(
                "end-to-end success lacks a required stage or lift")


def _validate_trials(trials, matrix):
    if len(trials) != 36:
        raise PaperMetricError("paper benchmark requires exactly 36 trials")
    expected = {item.scenario_id: item for item in matrix.scenarios}
    pairs = Counter()
    downstream = set()
    for index, row in enumerate(trials):
        if not isinstance(row, dict) or not REQUIRED_FIELDS.issubset(row):
            raise PaperMetricError("trial {} schema is incomplete".format(index))
        if not row["infrastructure_complete"]:
            raise PaperMetricError("infrastructure incomplete for {}".format(
                row["scenario_id"]))
        scenario = expected.get(row["scenario_id"])
        if scenario is None or row["difficulty"] != scenario.condition:
            raise PaperMetricError("scenario identity is invalid")
        if row["scenario_hash"] != canonical_paper_scenario_hash(scenario):
            raise PaperMetricError("scenario hash mismatch")
        strategy = row["strategy"]
        if strategy not in matrix.strategies:
            raise PaperMetricError("strategy is invalid")
        pairs[(row["scenario_id"], strategy)] += 1
        source = row["downstream_source_hash"]
        if not isinstance(source, str) or not source:
            raise PaperMetricError("downstream source hash is missing")
        downstream.add(source)
        _validate_stage_order(row)
    if any(pairs[(scenario.scenario_id, strategy)] != 1
           for scenario in matrix.scenarios for strategy in matrix.strategies):
        raise PaperMetricError("matrix does not contain one exact strategy pair")
    if len(downstream) != 1:
        raise PaperMetricError("downstream source mismatch")


def summarize_paper_benchmark(trials, matrix):
    trials = list(trials)
    _validate_trials(trials, matrix)
    by_condition = {}
    paired_deltas = {}
    for condition in CONDITIONS:
        by_condition[condition] = {}
        for strategy in matrix.strategies:
            rows = [row for row in trials
                    if row["difficulty"] == condition and
                    row["strategy"] == strategy]
            by_condition[condition][strategy] = _group(rows)
        ground = by_condition[condition]["ground"]
        aerial = by_condition[condition]["aerial"]
        paired_deltas[condition] = {
            "initial_detection_rate": (
                aerial["initial_detection_rate"] -
                ground["initial_detection_rate"]),
            "end_to_end_rate": (
                aerial["end_to_end_rate"] - ground["end_to_end_rate"]),
            "mean_coarse_time": (
                aerial["coarse_perception_time"]["mean"] -
                ground["coarse_perception_time"]["mean"]),
            "mean_total_task_time": (
                aerial["total_task_time"]["mean"] -
                ground["total_task_time"]["mean"]),
        }
    by_strategy = {
        strategy: _group([row for row in trials if row["strategy"] == strategy])
        for strategy in matrix.strategies
    }
    failure_distribution = {
        condition: {
            strategy: dict(sorted(Counter(
                row["failure_stage"] for row in trials
                if row["difficulty"] == condition and
                row["strategy"] == strategy and row["failure_stage"]
            ).items()))
            for strategy in matrix.strategies
        }
        for condition in CONDITIONS
    }
    o1t0_ground = by_condition["O1T0"]["ground"]
    o1t0_aerial = by_condition["O1T0"]["aerial"]
    o1t0_task_benefit = (
        o1t0_aerial["initial_detection_rate"] >
        o1t0_ground["initial_detection_rate"] and
        o1t0_aerial["end_to_end_rate"] > o1t0_ground["end_to_end_rate"])
    t1_pose_only_insufficient = any(
        by_condition[condition]["aerial"]["initial_detection_rate"] >
        by_condition[condition]["aerial"]["end_to_end_rate"]
        for condition in ("O0T1", "O1T1")
    )
    return {
        "completion_count": len(trials),
        "scenario_count": len(matrix.scenarios),
        "by_condition": by_condition,
        "by_strategy": by_strategy,
        "paired_deltas": paired_deltas,
        "failure_distribution": failure_distribution,
        "o1t0_task_benefit": o1t0_task_benefit,
        "t1_pose_only_insufficient": t1_pose_only_insufficient,
        "downstream_source_hash": trials[0]["downstream_source_hash"],
    }
