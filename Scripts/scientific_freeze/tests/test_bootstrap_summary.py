import copy
import json
import pathlib
import subprocess
import tempfile
import unittest


from hermetic_runtime.bootstrap import REQUIRED_SENSOR_TOPICS
from hermetic_runtime.bootstrap_summary import summarize_bootstrap_audit
from hermetic_runtime.readiness import evaluate_readiness
from tests.test_readiness import EXPECTED_COMMIT, EXPECTED_TREE, valid_evidence


PAPER_ROOT = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")
TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]


def process_report():
    roles = {
        name: {
            "pid": 100 + index,
            "start_time_ticks": 1000 + index,
            "state": "T" if name == "preflight_gate" else "S",
        }
        for index, name in enumerate((
            "roscore_master", "gzserver", "px4", "mavros",
            "orchestrator", "preflight_gate"))
    }
    wrapper = {"pid": 110, "start_time_ticks": 1110}
    payload = {"pid": 111, "start_time_ticks": 1111}
    return {
        "complete": True,
        "failure_reasons": [],
        "missing_roles": [],
        "duplicate_roles": [],
        "roles": roles,
        "forbidden_hits": [],
        "gzserver_contract": {
            "complete": True,
            "failure_reasons": [],
            "wrapper_candidates": [wrapper],
            "payload_candidates": [payload],
            "foreign_payloads": [],
            "accepted_wrapper": wrapper,
            "accepted_payload": payload,
        },
        "environment_audits": {
            role: {
                "complete": True, "violations": [], "forbidden_hits": [],
            }
            for role in roles
        },
    }


def valid_nested_audit():
    process = process_report()
    gate = process["roles"]["preflight_gate"]
    plugin_records = [{
        "library": f"librequired_{index:02d}.so",
        "loaded": True,
        "mapped_paths": [f"/media/lu/P450_PAPER/P450-PAPER/lib/{index}.so"],
        "allowed_mapped_paths": [
            f"/media/lu/P450_PAPER/P450-PAPER/lib/{index}.so"],
    } for index in range(22)]
    return {
        "schema_version": 1,
        "kind": "GATE_HELD_INFRASTRUCTURE_BOOTSTRAP",
        "status": "PASS",
        "complete": True,
        "failure_reasons": [],
        "errors": [],
        "configuration": {
            "mission_gate_policy": "NEVER_RELEASE",
            "required_sensor_topics": list(REQUIRED_SENSOR_TOPICS),
        },
        "evaluation": {
            "complete": True,
            "failure_reasons": [],
            "check_count": 26,
        },
        "observation": {
            "process_audit": process,
            "post_sample_process_stability": {
                "complete": True,
                "failure_reasons": [],
                "gate_identity": {
                    "initial": [gate["pid"], gate["start_time_ticks"]],
                    "final": [gate["pid"], gate["start_time_ticks"]],
                },
                "identity_checks": {
                    "gzserver_wrapper": True,
                    "gzserver_payload": True,
                },
            },
            "gate": {
                "sentinel_complete": True,
                "state": "T",
                "release_token_present": False,
                "resume_ack_present": False,
            },
            "plugin_loading": {
                "required_count": 22,
                "loaded_count": 22,
                "missing_required": [],
                "records": plugin_records,
            },
            "topics": {
                topic: {
                    "present": True,
                    "message_received": True,
                    "returncode": 0,
                }
                for topic in REQUIRED_SENSOR_TOPICS
            },
            "historical_path_audit": {"hit_count": 0, "hits": []},
            "loader_log_audit": {
                "scanned_file_count": 4,
                "error_count": 0,
                "errors": [],
            },
            "mission_boundary": {
                "release_token_present": False,
                "resume_ack_present": False,
                "result_present": False,
                "acceptance_present": False,
                "t0_latched": False,
                "dangerous_states": [],
                "ground_activity_states": [],
            },
            "mavros_state": {
                "message_received": True,
                "connected": True,
                "armed": False,
            },
            "viewpoint_state": {
                "message_received": True,
                "state": "IDLE",
                "generation": 0,
            },
        },
        "interlock_final": {
            "sentinel_present": True,
            "release_token_present": False,
            "resume_ack_present": False,
        },
        "teardown": {
            "complete": True,
            "owned_process_count_after": 0,
            "owned_processes_after": [],
            "owned_ports_clear": True,
            "fixed_network_ports_clear": True,
            "fixed_network_ports": [
                {"protocol": "tcp", "port": 4560, "available": True},
                {"protocol": "udp", "port": 14540, "available": True},
                {"protocol": "udp", "port": 14560, "available": True},
                {"protocol": "udp", "port": 14580, "available": True},
            ],
        },
    }


class BootstrapSummaryTest(unittest.TestCase):
    def assert_invalid(self, mutate, reason):
        nested = valid_nested_audit()
        mutate(nested)
        summary = summarize_bootstrap_audit(nested)
        self.assertFalse(summary["complete"], summary)
        self.assertIn(reason, summary["failure_reasons"])
        return summary

    def test_valid_nested_audit_maps_exact_readiness_fields(self):
        summary = summarize_bootstrap_audit(valid_nested_audit())
        self.assertTrue(summary["complete"], summary["failure_reasons"])
        expected = {
            "complete": True,
            "mission_gate_held": True,
            "release_token_present": False,
            "mission_activity_count": 0,
            "logical_gzserver_count": 1,
            "logical_gzserver_duplicate_count": 0,
            "required_plugins_loaded": True,
            "required_topic_count": 5,
            "missing_required_topics": [],
            "shared_library_loader_errors": [],
            "historical_path_hit_count": 0,
            "path_violation_count": 0,
            "teardown": {
                "complete": True,
                "owned_process_count_after": 0,
                "occupied_port_count_after": 0,
            },
        }
        for key, value in expected.items():
            self.assertEqual(value, summary[key], key)

        evidence = valid_evidence()
        evidence["bootstrap"] = summary
        readiness = evaluate_readiness(
            evidence, expected_commit=EXPECTED_COMMIT,
            expected_tree=EXPECTED_TREE)
        self.assertEqual("READY_FOR_ONE_PAPER_SMOKE", readiness["status"])

    def test_report_status_and_evaluation_are_independently_required(self):
        self.assert_invalid(
            lambda value: value.update(complete=False),
            "SOURCE_REPORT_NOT_COMPLETE")
        self.assert_invalid(
            lambda value: value.update(status="BLOCKER"),
            "SOURCE_STATUS_NOT_PASS")
        self.assert_invalid(
            lambda value: value["evaluation"].update(complete=False),
            "SOURCE_EVALUATION_INCOMPLETE")

    def test_post_sample_process_and_stopped_gate_are_required(self):
        self.assert_invalid(
            lambda value: value["observation"]["process_audit"].update(
                complete=False),
            "POST_SAMPLE_PROCESS_INCOMPLETE")
        self.assert_invalid(
            lambda value: value["observation"][
                "post_sample_process_stability"].update(complete=False),
            "POST_SAMPLE_IDENTITY_STABILITY_INCOMPLETE")
        self.assert_invalid(
            lambda value: value["observation"]["gate"].update(state="S"),
            "POST_SAMPLE_GATE_NOT_HELD")

    def test_exact_22_of_22_plugin_evidence_is_required(self):
        self.assert_invalid(
            lambda value: value["observation"]["plugin_loading"].update(
                loaded_count=21),
            "REQUIRED_PLUGIN_MAPPING_INCOMPLETE")
        self.assert_invalid(
            lambda value: value["observation"]["plugin_loading"][
                "records"][0].update(loaded=False),
            "REQUIRED_PLUGIN_RECORD_INVALID")

    def test_exact_five_required_topics_must_have_messages(self):
        self.assert_invalid(
            lambda value: value["observation"]["topics"][
                REQUIRED_SENSOR_TOPICS[0]].update(message_received=False),
            "REQUIRED_TOPIC_EVIDENCE_INCOMPLETE")
        self.assert_invalid(
            lambda value: value["configuration"].update(
                required_sensor_topics=list(REQUIRED_SENSOR_TOPICS[:-1])),
            "REQUIRED_TOPIC_CONTRACT_MISMATCH")

    def test_history_loader_and_path_policy_must_be_clean(self):
        self.assert_invalid(
            lambda value: value["observation"][
                "historical_path_audit"].update(hit_count=1),
            "HISTORICAL_PATH_HIT")
        self.assert_invalid(
            lambda value: value["observation"][
                "loader_log_audit"].update(error_count=1),
            "SHARED_LIBRARY_LOADER_ERROR")
        self.assert_invalid(
            lambda value: value["observation"]["process_audit"][
                "environment_audits"]["gzserver"].update(
                    complete=False, violations=[{"reason": "BAD_PATH"}]),
            "RUNTIME_PATH_VIOLATION")

    def test_release_t0_or_runtime_activity_fails_closed(self):
        self.assert_invalid(
            lambda value: value["observation"][
                "mission_boundary"].update(t0_latched=True),
            "MISSION_BOUNDARY_VIOLATION")
        self.assert_invalid(
            lambda value: value["interlock_final"].update(
                release_token_present=True),
            "MISSION_BOUNDARY_VIOLATION")
        self.assert_invalid(
            lambda value: value["observation"]["mavros_state"].update(
                armed=True),
            "MISSION_ACTIVITY_OBSERVED")

    def test_missing_negative_mission_evidence_fails_closed(self):
        self.assert_invalid(
            lambda value: value["observation"]["mission_boundary"].pop(
                "t0_latched"),
            "MISSION_BOUNDARY_EVIDENCE_INCOMPLETE")
        self.assert_invalid(
            lambda value: value["interlock_final"].pop(
                "release_token_present"),
            "MISSION_BOUNDARY_EVIDENCE_INCOMPLETE")

    def test_every_required_role_has_a_complete_path_audit(self):
        self.assert_invalid(
            lambda value: value["observation"]["process_audit"][
                "environment_audits"].pop("gzserver"),
            "RUNTIME_PATH_VIOLATION")

    def test_teardown_requires_zero_processes_and_all_ports_clear(self):
        summary = self.assert_invalid(
            lambda value: value["teardown"].update(
                complete=False, owned_process_count_after=1,
                owned_ports_clear=False),
            "BOOTSTRAP_TEARDOWN_INCOMPLETE")
        self.assertEqual(1, summary["teardown"]["owned_process_count_after"])
        self.assertGreater(summary["teardown"]["occupied_port_count_after"], 0)


class BootstrapSummaryCliTest(unittest.TestCase):
    def test_cli_writes_compatible_summary_without_runtime(self):
        script = TOOLS_ROOT / "bin/summarize_bootstrap_audit.py"
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            source = root / "nested.json"
            output = root / "summary.json"
            source.write_text(json.dumps(valid_nested_audit()))
            result = subprocess.run(
                ("/usr/bin/python3", str(script), "--input", str(source),
                 "--output", str(output)),
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                timeout=5.0, check=False)
            self.assertEqual(0, result.returncode, result.stderr)
            self.assertTrue(json.loads(output.read_text())["complete"])

    def test_cli_help_does_not_require_runtime(self):
        script = TOOLS_ROOT / "bin/summarize_bootstrap_audit.py"
        result = subprocess.run(
            ("/usr/bin/python3", str(script), "--help"),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            timeout=5.0, check=False)
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("readiness-compatible bootstrap summary", result.stdout)


if __name__ == "__main__":
    unittest.main()
