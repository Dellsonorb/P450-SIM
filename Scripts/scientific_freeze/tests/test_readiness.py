import copy
import unittest

from hermetic_runtime.readiness import evaluate_readiness


EXPECTED_COMMIT = "6809c15e3919d1aa3acb6518ad61c49e4150435f"
EXPECTED_TREE = "bde8996e938d93707da2b39c9655f8dd876f847b"


def valid_evidence():
    return {
        "plugin_contract": {
            "contract_complete": True,
            "runtime_ready": True,
            "blocking": False,
            "required_missing_count": 0,
            "candidate": {
                "head": EXPECTED_COMMIT,
                "clean": True,
            },
        },
        "shared_libraries": {
            "complete": True,
            "required_library_count": 22,
            "failures": [],
        },
        "bootstrap": {
            "complete": True,
            "mission_gate_held": True,
            "release_token_present": False,
            "mission_activity_count": 0,
            "logical_gzserver_count": 1,
            "logical_gzserver_duplicate_count": 0,
            "required_plugins_loaded": True,
            "required_topic_count": 7,
            "missing_required_topics": [],
            "shared_library_loader_errors": [],
            "historical_path_hit_count": 0,
            "path_violation_count": 0,
            "teardown": {
                "complete": True,
                "owned_process_count_after": 0,
                "occupied_port_count_after": 0,
            },
        },
        "gt": {
            "active_forbidden_count": 0,
            "active_forbidden": [],
            "missing_declared_matches": [],
            "unclassified_matches": [],
        },
        "rbp": {
            "passed": True,
            "scientific_method_key": "rbp",
            "candidate_sample_count": 36,
            "map_sha256": (
                "915e8a2faf8651d0ec900a3b7594605d169abeac851d6d3e1b0076bb66ed9d82"),
            "expected_map_sha256": (
                "915e8a2faf8651d0ec900a3b7594605d169abeac851d6d3e1b0076bb66ed9d82"),
            "numeric_config_sha256": (
                "ee5cb0fb1e741f418fcbfc80d6e898468c137ad76789877cf0b6cebac9f23bc6"),
            "expected_numeric_config_sha256": (
                "ee5cb0fb1e741f418fcbfc80d6e898468c137ad76789877cf0b6cebac9f23bc6"),
        },
        "artifact_lock": {
            "complete": True,
            "expected_file_count": 76,
            "matched_file_count": 76,
            "missing": [],
            "mismatched": [],
        },
        "source_freeze": {
            "complete": True,
            "head": EXPECTED_COMMIT,
            "tree": EXPECTED_TREE,
            "status_lines": 0,
            "ground_clean": True,
            "m1_m5_ground_frozen": True,
        },
        "tests": {
            "complete": True,
            "runtime_tests": {"passed": 80, "failed": 0},
            "candidate_tests": {"passed": 656, "failed": 0},
            "evidence_tests": {"passed": 6, "failed": 0},
        },
        "preservation": {
            "complete": True,
            "old_trial_digest_before": "a" * 64,
            "old_trial_digest_after": "a" * 64,
            "old_trial_bytes_before": 1234,
            "old_trial_bytes_after": 1234,
            "paper_smoke_started": False,
            "pilot_started": False,
            "formal_started": False,
        },
    }


class ReadinessTests(unittest.TestCase):
    def assert_blocked(self, mutate, reason):
        evidence = valid_evidence()
        mutate(evidence)
        report = evaluate_readiness(
            evidence, expected_commit=EXPECTED_COMMIT,
            expected_tree=EXPECTED_TREE)
        self.assertEqual(report["status"], "BLOCKER")
        self.assertIn(reason, report["failure_reasons"])

    def test_valid_evidence_is_ready(self):
        report = evaluate_readiness(
            valid_evidence(), expected_commit=EXPECTED_COMMIT,
            expected_tree=EXPECTED_TREE)
        self.assertEqual(report["status"], "READY_FOR_ONE_PAPER_SMOKE")
        self.assertEqual(report["failure_reasons"], [])
        self.assertTrue(report["complete"])

    def test_logical_gzserver_duplicate_blocks(self):
        self.assert_blocked(
            lambda e: e["bootstrap"].update(
                logical_gzserver_duplicate_count=1),
            "LOGICAL_GZSERVER_DUPLICATE")

    def test_missing_plugin_blocks(self):
        self.assert_blocked(
            lambda e: e["plugin_contract"].update(
                required_missing_count=1, runtime_ready=False,
                blocking=True),
            "REQUIRED_PLUGIN_MISSING")

    def test_unresolved_dependency_blocks(self):
        self.assert_blocked(
            lambda e: e["shared_libraries"].update(
                complete=False, failures=[{"reason": "LDD_NOT_FOUND"}]),
            "SHARED_LIBRARY_AUDIT_FAILED")

    def test_historical_path_blocks(self):
        self.assert_blocked(
            lambda e: e["bootstrap"].update(historical_path_hit_count=1),
            "HISTORICAL_PATH_HIT")

    def test_forbidden_gt_consumer_blocks(self):
        self.assert_blocked(
            lambda e: e["gt"].update(active_forbidden_count=1),
            "GT_FORBIDDEN_CONSUMER")

    def test_source_or_lock_drift_blocks(self):
        self.assert_blocked(
            lambda e: e["source_freeze"].update(head="bad"),
            "CANDIDATE_SOURCE_DRIFT")
        self.assert_blocked(
            lambda e: e["artifact_lock"].update(
                complete=False, mismatched=["f"]),
            "ARTIFACT_LOCK_FAILED")

    def test_dirty_candidate_blocks(self):
        self.assert_blocked(
            lambda e: e["source_freeze"].update(status_lines=1),
            "CANDIDATE_DIRTY")

    def test_bootstrap_mission_boundary_violation_blocks(self):
        self.assert_blocked(
            lambda e: e["bootstrap"].update(
                mission_activity_count=1, mission_gate_held=False),
            "MISSION_BOUNDARY_VIOLATION")

    def test_teardown_residue_blocks(self):
        self.assert_blocked(
            lambda e: e["bootstrap"]["teardown"].update(
                complete=False, owned_process_count_after=1),
            "BOOTSTRAP_TEARDOWN_FAILED")

    def test_old_trial_mutation_or_paper_run_blocks(self):
        self.assert_blocked(
            lambda e: e["preservation"].update(
                old_trial_digest_after="b" * 64),
            "PRIOR_FAILED_TRIAL_CHANGED")
        self.assert_blocked(
            lambda e: e["preservation"].update(paper_smoke_started=True),
            "FORBIDDEN_EXPERIMENT_STARTED")

    def test_missing_evidence_section_fails_closed(self):
        evidence = valid_evidence()
        del evidence["bootstrap"]
        report = evaluate_readiness(
            evidence, expected_commit=EXPECTED_COMMIT,
            expected_tree=EXPECTED_TREE)
        self.assertEqual(report["status"], "BLOCKER")
        self.assertIn("MISSING_EVIDENCE:bootstrap", report["failure_reasons"])


if __name__ == "__main__":
    unittest.main()
