"""Fail-closed aggregation for the infrastructure-only pre-smoke gate."""

from __future__ import annotations

import hashlib
import json
import pathlib
import time
from collections.abc import Mapping


REQUIRED_SECTIONS = (
    "plugin_contract",
    "shared_libraries",
    "bootstrap",
    "gt",
    "rbp",
    "artifact_lock",
    "source_freeze",
    "tests",
    "preservation",
)


def _mapping(value):
    return value if isinstance(value, Mapping) else {}


def _list(value):
    return value if isinstance(value, list) else []


def _failed_test_count(section):
    total = 0
    for value in _mapping(section).values():
        if isinstance(value, Mapping):
            try:
                total += int(value.get("failed", 0))
            except (TypeError, ValueError):
                return 1
    return total


def evaluate_readiness(evidence, *, expected_commit: str,
                       expected_tree: str):
    """Return the single allowed readiness decision and auditable checks."""
    source = _mapping(evidence)
    reasons = []
    checks = {}

    for name in REQUIRED_SECTIONS:
        present = isinstance(source.get(name), Mapping)
        checks[f"evidence_present:{name}"] = present
        if not present:
            reasons.append(f"MISSING_EVIDENCE:{name}")

    plugin = _mapping(source.get("plugin_contract"))
    plugin_ok = (
        plugin.get("contract_complete") is True and
        plugin.get("runtime_ready") is True and
        plugin.get("blocking") is False and
        plugin.get("required_missing_count") == 0)
    checks["required_plugin_contract"] = plugin_ok
    if not plugin_ok:
        reasons.append("REQUIRED_PLUGIN_MISSING")

    libraries = _mapping(source.get("shared_libraries"))
    libraries_ok = (
        libraries.get("complete") is True and
        isinstance(libraries.get("required_library_count"), int) and
        libraries.get("required_library_count", 0) > 0 and
        not _list(libraries.get("failures")))
    checks["shared_library_closure"] = libraries_ok
    if not libraries_ok:
        reasons.append("SHARED_LIBRARY_AUDIT_FAILED")

    bootstrap = _mapping(source.get("bootstrap"))
    logical_gz_ok = (
        bootstrap.get("logical_gzserver_count") == 1 and
        bootstrap.get("logical_gzserver_duplicate_count") == 0)
    checks["one_logical_gzserver"] = logical_gz_ok
    if not logical_gz_ok:
        reasons.append("LOGICAL_GZSERVER_DUPLICATE")

    history_ok = bootstrap.get("historical_path_hit_count") == 0
    checks["historical_path_clean"] = history_ok
    if not history_ok:
        reasons.append("HISTORICAL_PATH_HIT")

    path_ok = bootstrap.get("path_violation_count") == 0
    checks["runtime_path_policy"] = path_ok
    if not path_ok:
        reasons.append("RUNTIME_PATH_VIOLATION")

    bootstrap_infra_ok = (
        bootstrap.get("complete") is True and
        bootstrap.get("required_plugins_loaded") is True and
        isinstance(bootstrap.get("required_topic_count"), int) and
        bootstrap.get("required_topic_count", 0) > 0 and
        not _list(bootstrap.get("missing_required_topics")) and
        not _list(bootstrap.get("shared_library_loader_errors")))
    checks["bootstrap_infrastructure"] = bootstrap_infra_ok
    if not bootstrap_infra_ok:
        reasons.append("BOOTSTRAP_INFRASTRUCTURE_FAILED")

    mission_boundary_ok = (
        bootstrap.get("mission_gate_held") is True and
        bootstrap.get("release_token_present") is False and
        bootstrap.get("mission_activity_count") == 0)
    checks["mission_boundary_held"] = mission_boundary_ok
    if not mission_boundary_ok:
        reasons.append("MISSION_BOUNDARY_VIOLATION")

    teardown = _mapping(bootstrap.get("teardown"))
    teardown_ok = (
        teardown.get("complete") is True and
        teardown.get("owned_process_count_after") == 0 and
        teardown.get("occupied_port_count_after") == 0)
    checks["bootstrap_teardown"] = teardown_ok
    if not teardown_ok:
        reasons.append("BOOTSTRAP_TEARDOWN_FAILED")

    gt = _mapping(source.get("gt"))
    gt_ok = (
        gt.get("active_forbidden_count") == 0 and
        not _list(gt.get("active_forbidden")) and
        not _list(gt.get("missing_declared_matches")) and
        not _list(gt.get("unclassified_matches")))
    checks["gt_forbidden_zero"] = gt_ok
    if not gt_ok:
        reasons.append("GT_FORBIDDEN_CONSUMER")

    rbp = _mapping(source.get("rbp"))
    rbp_ok = (
        rbp.get("passed") is True and
        rbp.get("scientific_method_key") == "rbp" and
        rbp.get("candidate_sample_count") == 36 and
        rbp.get("map_sha256") == rbp.get("expected_map_sha256") and
        rbp.get("numeric_config_sha256") ==
        rbp.get("expected_numeric_config_sha256"))
    checks["rbp_semantics_frozen"] = rbp_ok
    if not rbp_ok:
        reasons.append("RBP_SEMANTICS_DRIFT")

    lock = _mapping(source.get("artifact_lock"))
    lock_ok = (
        lock.get("complete") is True and
        lock.get("expected_file_count") == 76 and
        lock.get("matched_file_count") == 76 and
        not _list(lock.get("missing")) and
        not _list(lock.get("mismatched")))
    checks["artifact_lock"] = lock_ok
    if not lock_ok:
        reasons.append("ARTIFACT_LOCK_FAILED")

    freeze = _mapping(source.get("source_freeze"))
    source_ok = (
        freeze.get("complete") is True and
        freeze.get("head") == expected_commit and
        freeze.get("tree") == expected_tree and
        freeze.get("m1_m5_ground_frozen") is True and
        freeze.get("ground_clean") is True and
        _mapping(plugin.get("candidate")).get("head") == expected_commit and
        _mapping(plugin.get("candidate")).get("clean") is True)
    checks["candidate_source_freeze"] = source_ok
    if not source_ok:
        reasons.append("CANDIDATE_SOURCE_DRIFT")

    clean = freeze.get("status_lines") == 0
    checks["candidate_clean"] = clean
    if not clean:
        reasons.append("CANDIDATE_DIRTY")

    tests = _mapping(source.get("tests"))
    tests_ok = tests.get("complete") is True and _failed_test_count(tests) == 0
    checks["tests"] = tests_ok
    if not tests_ok:
        reasons.append("TESTS_FAILED")

    preservation = _mapping(source.get("preservation"))
    trial_unchanged = (
        preservation.get("complete") is True and
        preservation.get("old_trial_digest_before") ==
        preservation.get("old_trial_digest_after") and
        preservation.get("old_trial_bytes_before") ==
        preservation.get("old_trial_bytes_after"))
    checks["prior_failed_trial_immutable"] = trial_unchanged
    if not trial_unchanged:
        reasons.append("PRIOR_FAILED_TRIAL_CHANGED")

    experiment_boundary = all(
        preservation.get(key) is False for key in
        ("paper_smoke_started", "pilot_started", "formal_started"))
    checks["no_forbidden_experiment"] = experiment_boundary
    if not experiment_boundary:
        reasons.append("FORBIDDEN_EXPERIMENT_STARTED")

    reasons = sorted(set(reasons))
    status = "READY_FOR_ONE_PAPER_SMOKE" if not reasons else "BLOCKER"
    return {
        "schema_version": 1,
        "status": status,
        "complete": not reasons,
        "expected_commit": expected_commit,
        "expected_tree": expected_tree,
        "checks": checks,
        "failure_reasons": reasons,
    }


def load_evidence_manifest(path: pathlib.Path):
    manifest_path = pathlib.Path(path).resolve(strict=True)
    payload = json.loads(manifest_path.read_text(encoding="utf-8"))
    if not isinstance(payload, Mapping):
        raise ValueError("readiness input manifest must be an object")
    evidence = {}
    input_digests = {}
    for name in REQUIRED_SECTIONS:
        raw_path = payload.get(name)
        if not isinstance(raw_path, str) or not raw_path:
            continue
        source_path = pathlib.Path(raw_path)
        if not source_path.is_absolute():
            source_path = manifest_path.parent / source_path
        source_path = source_path.resolve(strict=True)
        raw = source_path.read_bytes()
        evidence[name] = json.loads(raw.decode("utf-8"))
        input_digests[name] = {
            "path": str(source_path),
            "sha256": hashlib.sha256(raw).hexdigest(),
            "size_bytes": len(raw),
        }
    return evidence, input_digests


def build_readiness_report(manifest_path: pathlib.Path, *,
                           expected_commit: str, expected_tree: str):
    evidence, input_digests = load_evidence_manifest(manifest_path)
    report = evaluate_readiness(
        evidence, expected_commit=expected_commit,
        expected_tree=expected_tree)
    report.update({
        "generated_wall_time": time.time(),
        "input_manifest": str(pathlib.Path(manifest_path).resolve()),
        "inputs": input_digests,
    })
    return report
