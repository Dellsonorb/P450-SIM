"""Strict paired aggregation for the M3 Ground/aerial benchmark."""

from collections import Counter
import math
import statistics

from ground_aerial_benchmark.scenarios import canonical_scenario_hash


class MetricError(ValueError):
    pass


REQUIRED_FIELDS = {
    "scenario_id", "difficulty", "strategy", "scenario_hash",
    "downstream_source_hash", "infrastructure_complete",
    "initial_detection_success", "coarse_pose_error",
    "coarse_perception_time", "approach_success", "navigation_success",
    "refine_success", "planning_success", "grasp_success",
    "end_to_end_success", "total_task_time", "failure_stage",
    "p450_flight_time", "p450_flight_distance", "brick_lift",
    "ground_refine_pose_error", "navigation_error",
}


def _rate(rows, key):
    return sum(bool(row[key]) for row in rows) / float(len(rows))


def _statistics(values):
    finite = [float(value) for value in values
              if value is not None and math.isfinite(float(value))]
    if not finite:
        return {"count": 0, "mean": None, "median": None,
                "min": None, "max": None}
    return {
        "count": len(finite),
        "mean": statistics.mean(finite),
        "median": statistics.median(finite),
        "min": min(finite),
        "max": max(finite),
    }


def _group(rows):
    errors = {}
    refine_errors = {}
    for name in ("xy", "z", "position", "yaw"):
        errors[name] = _statistics(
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
        "coarse_pose_error": errors,
        "ground_refine_pose_error": refine_errors,
        "navigation_error": navigation_errors,
        "coarse_perception_time": _statistics(
            row["coarse_perception_time"] for row in rows),
        "total_task_time": _statistics(row["total_task_time"] for row in rows),
        "p450_flight_time": _statistics(row["p450_flight_time"] for row in rows),
        "p450_flight_distance": _statistics(
            row["p450_flight_distance"] for row in rows),
    }


def _validate_trials(trials, matrix):
    if len(trials) != 30:
        raise MetricError("benchmark requires exactly 30 completed trials")
    expected = {item.scenario_id: item for item in matrix.scenarios}
    pairs = Counter()
    downstream = set()
    for index, row in enumerate(trials):
        if not isinstance(row, dict) or not REQUIRED_FIELDS.issubset(row):
            raise MetricError("trial {} schema is incomplete".format(index))
        if not row["infrastructure_complete"]:
            raise MetricError("infrastructure incomplete for {}".format(
                row["scenario_id"]))
        scenario = expected.get(row["scenario_id"])
        if scenario is None or row["difficulty"] != scenario.difficulty:
            raise MetricError("scenario identity is invalid")
        if row["scenario_hash"] != canonical_scenario_hash(scenario):
            raise MetricError("scenario hash mismatch")
        strategy = row["strategy"]
        if strategy not in matrix.strategies:
            raise MetricError("strategy is invalid")
        pairs[(row["scenario_id"], strategy)] += 1
        value = row["downstream_source_hash"]
        if not isinstance(value, str) or not value:
            raise MetricError("downstream source hash is missing")
        downstream.add(value)
        if row["end_to_end_success"] and not (
                row["initial_detection_success"] and
                row["approach_success"] and row["navigation_success"] and
                row["refine_success"] and row["planning_success"] and
                row["grasp_success"] and
                row["brick_lift"] is not None and
                math.isfinite(float(row["brick_lift"])) and
                float(row["brick_lift"]) >= 0.10):
            raise MetricError("end-to-end success lacks a required stage or lift")
    if any(pairs[(scenario.scenario_id, strategy)] != 1
           for scenario in matrix.scenarios for strategy in matrix.strategies):
        raise MetricError("matrix does not contain one exact strategy pair")
    if len(downstream) != 1:
        raise MetricError("downstream source mismatch")


def summarize_benchmark(trials, matrix):
    trials = list(trials)
    _validate_trials(trials, matrix)
    by_difficulty = {}
    paired_deltas = {}
    for difficulty in ("Easy", "Medium", "Hard"):
        by_difficulty[difficulty] = {}
        for strategy in matrix.strategies:
            rows = [row for row in trials
                    if row["difficulty"] == difficulty
                    and row["strategy"] == strategy]
            by_difficulty[difficulty][strategy] = _group(rows)
        ground = by_difficulty[difficulty]["ground"]
        aerial = by_difficulty[difficulty]["aerial"]
        paired_deltas[difficulty] = {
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
        strategy: dict(sorted(Counter(
            row["failure_stage"] for row in trials
            if row["strategy"] == strategy and row["failure_stage"]
        ).items()))
        for strategy in matrix.strategies
    }
    initial_benefit = any(
        paired_deltas[difficulty]["initial_detection_rate"] > 0.0
        for difficulty in ("Medium", "Hard"))
    end_to_end_benefit = any(
        paired_deltas[difficulty]["end_to_end_rate"] > 0.0
        for difficulty in ("Medium", "Hard"))
    return {
        "completion_count": len(trials),
        "scenario_count": len(matrix.scenarios),
        "by_difficulty": by_difficulty,
        "by_strategy": by_strategy,
        "paired_deltas": paired_deltas,
        "failure_distribution": failure_distribution,
        "initial_detection_benefit": initial_benefit,
        "end_to_end_benefit": end_to_end_benefit,
        "quantitative_p450_benefit": end_to_end_benefit,
        "downstream_source_hash": trials[0]["downstream_source_hash"],
    }
