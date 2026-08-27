"""Deterministic, dependency-light aggregation of sealed paper trials."""

from __future__ import annotations

import csv
import hashlib
import json
import math
import pathlib
import statistics
from collections import Counter, defaultdict
from typing import Any, Iterable, Mapping

import yaml


STAGES = (
    "detection", "approach", "navigation", "refine", "planning",
    "grasp", "lift", "e2e",
)
CONTINUOUS = (
    "task_time", "path_length", "approach_selection_time",
    "candidate_count", "feasible_candidate_count", "coarse_pose_error",
    "coarse_perception_time", "bev_coverage", "bev_free_ratio",
    "bev_occupied_ratio", "bev_unknown_ratio", "navigation_time",
    "navigation_xy_error", "navigation_yaw_error", "refine_error",
    "p450_flight_time", "p450_flight_distance", "lift_height",
)


def _read_json(path):
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, Mapping):
        raise ValueError(f"{path} must contain a JSON object")
    return value


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _bool(value):
    return value if isinstance(value, bool) else None


def _nested(document, *path):
    value = document
    for key in path:
        if not isinstance(value, Mapping):
            return None
        value = value.get(key)
    return value


def _error_position(value):
    return _finite(value.get("position")) if isinstance(value, Mapping) else None


def _infer_factors(scenario):
    family = scenario.get("family")
    environment = scenario.get("environment") or {}
    occlusion = environment.get("occlusion_class")
    traversal = environment.get("traversability_class")
    if family in ("O0T0", "O1T0", "O0T1", "O1T1"):
        occlusion = occlusion or family[:2]
        traversal = traversal or family[2:]
    elif family == "T2":
        traversal = traversal or "T2"
    return family, occlusion, traversal


def _trial_row(trial):
    manifest = _read_json(trial / "manifest.json")
    metrics = _read_json(trial / "metrics.json")
    scenario = yaml.safe_load((trial / "scenario.yaml").read_text(
        encoding="utf-8")) or {}
    if not isinstance(scenario, Mapping):
        raise ValueError(f"{trial}/scenario.yaml must contain a mapping")
    family, occlusion, traversal = _infer_factors(scenario)
    infrastructure = metrics.get("infrastructure") or {}
    execution = manifest.get("execution_grade") or {}
    evaluator = manifest.get("evaluator") or {}
    invalid = bool(
        metrics.get("trial_status") == "INVALID_TRIAL" or
        evaluator.get("invalid_trial") is True)
    infra_failed = infrastructure.get("complete") is not True or \
        metrics.get("trial_status") == "INFRASTRUCTURE_FAILED"
    paper_grade = execution.get("paper_grade") is True
    included = paper_grade and not invalid and not infra_failed

    perception = metrics.get("perception") or {}
    navigation = metrics.get("navigation") or {}
    manipulation = metrics.get("manipulation") or {}
    end = metrics.get("end_to_end") or {}
    aerial = perception.get("aerial_map") or {}
    lift_height = _finite(manipulation.get("lift_height"))
    stages = {
        "detection": _bool(perception.get("detection_success")),
        "approach": _bool(navigation.get("approach_generation")),
        "navigation": _bool(navigation.get("success")),
        "refine": _bool(manipulation.get("refine_success")),
        "planning": _bool(manipulation.get("planning_success")),
        "grasp": _bool(manipulation.get("grasp_success")),
        "lift": None if lift_height is None else lift_height >= 0.10,
        "e2e": _bool(end.get("retrieval_success")),
    }
    row = {
        "trial_path": str(trial),
        "trial_id": manifest.get("trial_id") or trial.name,
        "method": manifest.get("method") or manifest.get("adapter"),
        "scenario_id": scenario.get("scenario_id") or scenario.get("id"),
        "scenario_family": family,
        "occlusion_factor": occlusion,
        "traversability_factor": traversal,
        "paper_grade": paper_grade,
        "infrastructure_failed": infra_failed,
        "invalid_trial": invalid,
        "included_in_scientific_stats": included,
        "trial_status": metrics.get("trial_status"),
        "failure_stage": end.get("failure_stage"),
        "task_time": _finite(end.get("total_task_time")),
        "path_length": _finite(navigation.get("path_length")),
        "approach_selection_time": _finite(
            navigation.get("approach_selection_time")),
        "candidate_count": _finite(navigation.get("candidate_count")),
        "feasible_candidate_count": _finite(
            navigation.get("feasible_candidate_count")),
        "coarse_pose_error": _error_position(
            perception.get("coarse_pose_error")),
        "coarse_perception_time": _finite(
            perception.get("coarse_perception_time")),
        "bev_coverage": _finite(aerial.get("coverage")),
        "bev_free_ratio": _finite(aerial.get("free_ratio")),
        "bev_occupied_ratio": _finite(aerial.get("occupied_ratio")),
        "bev_unknown_ratio": _finite(aerial.get("unknown_ratio")),
        "navigation_time": _finite(navigation.get("time")),
        "navigation_xy_error": _finite(navigation.get("xy_error")),
        "navigation_yaw_error": _finite(navigation.get("yaw_error")),
        "refine_error": _error_position(manipulation.get("refine_error")),
        "p450_flight_time": _finite(perception.get("p450_flight_time")),
        "p450_flight_distance": _finite(
            perception.get("p450_flight_distance")),
        "lift_height": lift_height,
    }
    for stage, value in stages.items():
        row[stage + "_success"] = value
    return row


def wilson_interval(successes, total, z=1.959963984540054):
    if total <= 0:
        return None, None
    probability = float(successes) / total
    denominator = 1.0 + z * z / total
    center = (probability + z * z / (2.0 * total)) / denominator
    spread = z * math.sqrt(
        probability * (1.0 - probability) / total +
        z * z / (4.0 * total * total)) / denominator
    return max(0.0, center - spread), min(1.0, center + spread)


def _aggregate(rows, key_fields):
    grouped = defaultdict(list)
    for row in rows:
        grouped[tuple(row.get(key) for key in key_fields)].append(row)
    output = []
    for key, values in sorted(grouped.items(), key=lambda item: tuple(
            "" if value is None else str(value) for value in item[0])):
        record = dict(zip(key_fields, key))
        record["total_valid_trials"] = len(values)
        for stage in STAGES:
            observations = [row[stage + "_success"] for row in values
                            if row[stage + "_success"] is not None]
            successes = sum(value is True for value in observations)
            total = len(observations)
            low, high = wilson_interval(successes, total)
            record[stage + "_success_count"] = successes
            record[stage + "_total"] = total
            record[stage + "_success_rate"] = (
                float(successes) / total if total else None)
            record[stage + "_ci_low"] = low
            record[stage + "_ci_high"] = high
        for metric in CONTINUOUS:
            observations = [row[metric] for row in values
                            if row.get(metric) is not None]
            record[metric + "_count"] = len(observations)
            record[metric + "_mean"] = (
                statistics.fmean(observations) if observations else None)
            record[metric + "_median"] = (
                statistics.median(observations) if observations else None)
        output.append(record)
    return output


def _scenario_aggregates(rows):
    output = []
    for level, fields in (
            ("scenario_id", ("method", "scenario_id")),
            ("scenario_family", ("method", "scenario_family")),
            ("occlusion_factor", ("method", "occlusion_factor")),
            ("traversability_factor", ("method", "traversability_factor"))):
        for row in _aggregate(rows, fields):
            row["group_level"] = level
            output.append(row)
    return output


def _stage_rows(rows):
    output = []
    for aggregate in _aggregate(
            rows, ("method", "scenario_family", "occlusion_factor",
                   "traversability_factor")):
        for stage in STAGES:
            output.append({
                "method": aggregate["method"],
                "scenario_family": aggregate["scenario_family"],
                "occlusion_factor": aggregate["occlusion_factor"],
                "traversability_factor": aggregate["traversability_factor"],
                "stage": stage,
                "success_count": aggregate[stage + "_success_count"],
                "total_valid_trials": aggregate[stage + "_total"],
                "success_rate": aggregate[stage + "_success_rate"],
                "ci_low": aggregate[stage + "_ci_low"],
                "ci_high": aggregate[stage + "_ci_high"],
            })
    return output


def _failure_rows(rows):
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row.get("method"), row.get("scenario_family"))].append(row)
    output = []
    for (method, family), values in sorted(grouped.items(), key=str):
        counts = Counter(row.get("failure_stage") for row in values
                         if row.get("failure_stage"))
        for stage, count in sorted(counts.items()):
            output.append({
                "method": method, "scenario_family": family,
                "failure_stage": stage, "failure_count": count,
                "total_valid_trials": len(values),
                "failure_rate": float(count) / len(values),
            })
    return output


def discover_trials(roots: Iterable[pathlib.Path]):
    found = set()
    for root in roots:
        root = pathlib.Path(root).resolve()
        candidates = [root / "manifest.json"] if root.is_dir() else []
        if root.is_dir():
            candidates.extend(root.rglob("manifest.json"))
        for manifest in candidates:
            trial = manifest.parent
            if all((trial / name).is_file() for name in
                   ("manifest.json", "metrics.json", "scenario.yaml")):
                found.add(trial)
    return sorted(found)


def analyze_roots(roots):
    trials = discover_trials(roots)
    summary = [_trial_row(trial) for trial in trials]
    included = [row for row in summary
                if row["included_in_scientific_stats"]]
    exclusions = {
        "non_paper_grade": sum(not row["paper_grade"] for row in summary),
        "infrastructure_failed": sum(row["infrastructure_failed"]
                                     for row in summary),
        "invalid_trial": sum(row["invalid_trial"] for row in summary),
    }
    return {
        "summary": summary,
        "method_summary": _aggregate(included, ("method",)),
        "scenario_summary": _scenario_aggregates(included),
        "stage_success": _stage_rows(included),
        "failure_distribution": _failure_rows(included),
        "exclusions": exclusions,
        "discovered_trial_count": len(summary),
        "included_trial_count": len(included),
    }


def _write_csv(path, rows):
    columns = []
    for row in rows:
        for key in row:
            if key not in columns:
                columns.append(key)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: "" if value is None else value
                             for key, value in row.items()})


def write_analysis(result, output_dir):
    output = pathlib.Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    tables = {
        "summary.csv": result["summary"],
        "method_summary.csv": result["method_summary"],
        "scenario_summary.csv": result["scenario_summary"],
        "stage_success.csv": result["stage_success"],
        "failure_distribution.csv": result["failure_distribution"],
    }
    hashes = {}
    for name, rows in tables.items():
        path = output / name
        _write_csv(path, rows)
        hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest = {
        "schema_version": 1,
        "discovered_trial_count": result["discovered_trial_count"],
        "included_trial_count": result["included_trial_count"],
        "exclusions": result["exclusions"],
        "tables": hashes,
        "confidence_interval": "Wilson score, 95%",
        "missing_value_policy": "empty CSV cell / JSON null; never zero-filled",
    }
    (output / "analysis_manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    return manifest
