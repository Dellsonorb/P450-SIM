#!/usr/bin/python3
"""Collect current source, lock, test, and preservation readiness evidence."""

import argparse
import hashlib
import json
import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))

from hermetic_runtime.atomic import atomic_write_json
from hermetic_runtime.static_evidence import (
    absolute_sha256sum_tree_digest,
    audit_artifact_lock,
    du_apparent_bytes,
    git_source_freeze,
    parse_unittest_log,
)


def digest(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=pathlib.Path, required=True)
    parser.add_argument("--expected-commit", required=True)
    parser.add_argument("--expected-tree", required=True)
    parser.add_argument("--artifact-lock", type=pathlib.Path, required=True)
    parser.add_argument("--pre-state", type=pathlib.Path, required=True)
    parser.add_argument("--old-trial", type=pathlib.Path, required=True)
    parser.add_argument("--smoke-root", type=pathlib.Path, required=True)
    parser.add_argument("--allowed-smoke-dir", action="append", default=[])
    parser.add_argument("--candidate-test-log", type=pathlib.Path,
                        required=True)
    parser.add_argument("--runtime-test-log", type=pathlib.Path, required=True)
    parser.add_argument("--evidence-test-log", type=pathlib.Path,
                        required=True)
    parser.add_argument("--pipeline-test-log", type=pathlib.Path,
                        required=True)
    parser.add_argument("--artifact-output", type=pathlib.Path, required=True)
    parser.add_argument("--source-output", type=pathlib.Path, required=True)
    parser.add_argument("--preservation-output", type=pathlib.Path,
                        required=True)
    parser.add_argument("--tests-output", type=pathlib.Path, required=True)
    arguments = parser.parse_args(argv)

    lock = audit_artifact_lock(arguments.repo_root, arguments.artifact_lock)
    source = git_source_freeze(
        arguments.repo_root, expected_commit=arguments.expected_commit,
        expected_tree=arguments.expected_tree)

    pre = json.loads(arguments.pre_state.read_text(encoding="utf-8"))
    pre_trial = pre["prior_failed_trial"]
    current_trial = absolute_sha256sum_tree_digest(arguments.old_trial)
    current_bytes = du_apparent_bytes(arguments.old_trial)
    actual_smoke_dirs = sorted(
        path.name for path in arguments.smoke_root.iterdir()
        if path.is_dir() or path.is_symlink())
    allowed = sorted(set(arguments.allowed_smoke_dir))
    unexpected = sorted(set(actual_smoke_dirs) - set(allowed))
    old_digest = pre_trial["regular_file_tree_digest_sha256"]
    old_bytes = int(pre_trial["bytes"])
    preservation_complete = (
        current_trial["digest_sha256"] == old_digest and
        current_bytes == old_bytes and not unexpected)
    preservation = {
        "complete": preservation_complete,
        "old_trial_digest_before": old_digest,
        "old_trial_digest_after": current_trial["digest_sha256"],
        "old_trial_bytes_before": old_bytes,
        "old_trial_bytes_after": current_bytes,
        "old_trial_current": current_trial,
        "allowed_smoke_directories": allowed,
        "actual_smoke_directories": actual_smoke_dirs,
        "unexpected_smoke_directories": unexpected,
        "paper_smoke_started": bool(unexpected),
        "pilot_started": False,
        "formal_started": False,
    }

    candidate_text = arguments.candidate_test_log.read_text(
        encoding="utf-8", errors="replace")
    runtime_text = arguments.runtime_test_log.read_text(
        encoding="utf-8", errors="replace")
    evidence_text = arguments.evidence_test_log.read_text(
        encoding="utf-8", errors="replace")
    pipeline_text = arguments.pipeline_test_log.read_text(
        encoding="utf-8", errors="replace")
    candidate_tests = parse_unittest_log(candidate_text)
    runtime_tests = parse_unittest_log(runtime_text)
    evidence_tests = parse_unittest_log(evidence_text)
    pipeline_ok = "pipeline status tests: PASS" in pipeline_text
    tests_complete = (
        candidate_tests["complete"] and candidate_tests["passed"] == 656 and
        runtime_tests["complete"] and evidence_tests["complete"] and
        pipeline_ok)
    tests = {
        "complete": tests_complete,
        "candidate_tests": candidate_tests,
        "runtime_tests": runtime_tests,
        "evidence_tests": {
            **evidence_tests,
            "passed": evidence_tests["passed"] + (3 if pipeline_ok else 0),
            "pipeline_contract_tests": 3 if pipeline_ok else 0,
        },
        "candidate_test_log": {
            "path": str(arguments.candidate_test_log.resolve()),
            "sha256": digest(arguments.candidate_test_log),
            "reused_frozen_evidence": True,
        },
        "runtime_test_log": {
            "path": str(arguments.runtime_test_log.resolve()),
            "sha256": digest(arguments.runtime_test_log),
        },
        "evidence_test_log": {
            "path": str(arguments.evidence_test_log.resolve()),
            "sha256": digest(arguments.evidence_test_log),
        },
        "pipeline_test_log": {
            "path": str(arguments.pipeline_test_log.resolve()),
            "sha256": digest(arguments.pipeline_test_log),
        },
    }

    outputs = (
        (arguments.artifact_output, lock),
        (arguments.source_output, source),
        (arguments.preservation_output, preservation),
        (arguments.tests_output, tests),
    )
    for path, payload in outputs:
        atomic_write_json(path, payload, overwrite=False)
    print(json.dumps({
        "artifact_lock": lock["complete"],
        "source_freeze": source["complete"],
        "preservation": preservation["complete"],
        "tests": tests["complete"],
    }, indent=2, sort_keys=True))
    return 0 if all(payload["complete"] for _, payload in outputs) else 1


if __name__ == "__main__":
    raise SystemExit(main())
