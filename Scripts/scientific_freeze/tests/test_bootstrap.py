import copy
import json
import pathlib
import subprocess
import tempfile
import unittest


from hermetic_runtime.bootstrap import (
    REQUIRED_SENSOR_TOPICS,
    BootstrapConfiguration,
    GateHeldBootstrap,
    evaluate_bootstrap_observation,
    evaluate_post_sample_process_audit,
    scan_runtime_logs,
)


PAPER_ROOT = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")
REPO = PAPER_ROOT / "source/P450-SIM"
CLEAN_DEVEL = PAPER_ROOT / "workspaces/clean-6809c15/devel"
PX4 = PAPER_ROOT / "workspaces/dependencies/px4"
PLUGIN_CONTRACT = (
    PAPER_ROOT / "workspaces/final-freeze-evidence/"
    "infrastructure-repair-6809c15-20260828/"
    "runtime-plugin-contract-postbuild.json"
)
WRAPPER = REPO / "Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash"


def successful_observation():
    return {
        "process_audit": {
            "complete": True,
            "failure_reasons": [],
            "roles": {
                name: {"pid": index + 100, "state": "T" if name ==
                       "preflight_gate" else "S"}
                for index, name in enumerate((
                    "roscore_master", "gzserver", "px4", "mavros",
                    "orchestrator", "preflight_gate"))
            },
            "gzserver_contract": {"complete": True},
            "forbidden_hit_count": 0,
        },
        "gate": {
            "sentinel_complete": True,
            "state": "T",
            "release_token_present": False,
            "resume_ack_present": False,
        },
        "ros_graph": {
            "nodes": [
                "/rosout", "/gazebo", "/uav1/mavros",
                "/system_baseline_trial_orchestrator",
                "/m2_shared_world_preflight_gate",
            ],
        },
        "models": {
            "names": ["ground_plane", "p450_D435i_mid360_0", "brick"],
        },
        "topics": {
            topic: {
                "present": True, "message_received": True,
                "returncode": 0,
            }
            for topic in REQUIRED_SENSOR_TOPICS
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
        "mission_boundary": {
            "release_token_present": False,
            "resume_ack_present": False,
            "result_present": False,
            "acceptance_present": False,
            "t0_latched": False,
            "dangerous_states": [],
            "ground_activity_states": [],
        },
        "plugin_loading": {
            "required_count": 22,
            "loaded_count": 22,
            "missing_required": [],
        },
        "loader_log_audit": {
            "scanned_file_count": 3,
            "error_count": 0,
            "errors": [],
        },
        "historical_path_audit": {
            "hit_count": 0,
            "hits": [],
        },
    }


class FakeBackend:
    def __init__(self, observation=None, teardown=None, observe_error=None):
        self.observation = observation or successful_observation()
        self.teardown_report = teardown or {
            "complete": True,
            "owned_process_count_after": 0,
            "owned_ports_clear": True,
            "fixed_network_ports_clear": True,
        }
        self.observe_error = observe_error
        self.events = []
        self.context = None

    def prepare(self, configuration, context):
        self.events.append("prepare")
        context.runtime_root.mkdir(parents=True)
        (context.runtime_root / "audit").mkdir()
        self.context = context
        return {"environment_preflight": {"complete": True}}

    def start(self, configuration, context):
        self.events.append("start")
        self.assert_gate_never_released(context)
        return {"root_pids": [101, 102]}

    def observe(self, configuration, context, handles):
        self.events.append("observe")
        self.assert_gate_never_released(context)
        if self.observe_error is not None:
            raise self.observe_error
        return copy.deepcopy(self.observation)

    def teardown(self, configuration, context, handles):
        self.events.append("teardown")
        self.assert_gate_never_released(context)
        return copy.deepcopy(self.teardown_report)

    @staticmethod
    def assert_gate_never_released(context):
        if context.release_token_path.exists():
            raise AssertionError("test backend observed a release token")
        if context.resume_ack_path.exists():
            raise AssertionError("test backend observed a resume acknowledgement")


class BootstrapTestCase(unittest.TestCase):
    def make_configuration(self, root):
        return BootstrapConfiguration(
            paper_root=PAPER_ROOT,
            runtime_root=root / "runtime",
            repo_root=REPO,
            clean_devel=CLEAN_DEVEL,
            px4_root=PX4,
            evidence_path=root / "evidence/bootstrap-runtime-audit.json",
            plugin_contract_path=PLUGIN_CONTRACT,
            expected_candidate_sha=(
                "6809c15e3919d1aa3acb6518ad61c49e4150435f"),
            startup_timeout=5.0,
            sample_timeout=1.0,
            teardown_timeout=1.0,
        )


class BootstrapConfigurationTest(BootstrapTestCase):
    def test_configuration_binds_exact_frozen_wrapper_and_clean_roots(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            config = self.make_configuration(pathlib.Path(temporary))
            self.assertEqual(WRAPPER.resolve(), config.adapter_path)
            self.assertEqual("clear_nominal_side_up", config.scenario_id)
            self.assertEqual(
                "p450_D435i_mid360_0", config.expected_p450_model)
            self.assertFalse(config.runtime_root.exists())

    def test_configuration_rejects_runtime_or_evidence_outside_paper_root(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            with self.assertRaisesRegex(ValueError, "runtime_root"):
                BootstrapConfiguration(
                    paper_root=PAPER_ROOT,
                    runtime_root=pathlib.Path("/tmp/escaped-runtime"),
                    repo_root=REPO, clean_devel=CLEAN_DEVEL, px4_root=PX4,
                    evidence_path=root / "evidence.json",
                    plugin_contract_path=PLUGIN_CONTRACT,
                    expected_candidate_sha="6809c15")
            with self.assertRaisesRegex(ValueError, "evidence_path"):
                BootstrapConfiguration(
                    paper_root=PAPER_ROOT, runtime_root=root / "runtime",
                    repo_root=REPO, clean_devel=CLEAN_DEVEL, px4_root=PX4,
                    evidence_path=pathlib.Path("/tmp/escaped-evidence.json"),
                    plugin_contract_path=PLUGIN_CONTRACT,
                    expected_candidate_sha="6809c15")


class BootstrapEvaluationTest(unittest.TestCase):
    def test_complete_gate_held_infrastructure_observation_passes(self):
        result = evaluate_bootstrap_observation(successful_observation())
        self.assertTrue(result["complete"], result["failure_reasons"])
        self.assertEqual([], result["failure_reasons"])

    def test_missing_or_unsampled_required_topic_blocks(self):
        for field in ("present", "message_received"):
            with self.subTest(field=field):
                observation = successful_observation()
                observation["topics"][REQUIRED_SENSOR_TOPICS[0]][field] = False
                result = evaluate_bootstrap_observation(observation)
                self.assertFalse(result["complete"])
                self.assertIn(
                    "REQUIRED_SENSOR_TOPIC_UNAVAILABLE:" +
                    REQUIRED_SENSOR_TOPICS[0], result["failure_reasons"])

    def test_missing_loaded_plugin_or_loader_error_blocks(self):
        observation = successful_observation()
        observation["plugin_loading"]["missing_required"] = [
            "/ssd/liblivox_laser_gazebo_plugins.so"]
        observation["plugin_loading"]["loaded_count"] = 21
        observation["loader_log_audit"]["error_count"] = 1
        observation["loader_log_audit"]["errors"] = [{
            "pattern": "cannot open shared object file",
        }]
        result = evaluate_bootstrap_observation(observation)
        self.assertFalse(result["complete"])
        self.assertIn("REQUIRED_PLUGIN_NOT_MAPPED",
                      result["failure_reasons"])
        self.assertIn("SHARED_LIBRARY_LOADER_ERROR",
                      result["failure_reasons"])

    def test_release_t0_takeoff_navigation_or_manipulation_evidence_blocks(self):
        observation = successful_observation()
        observation["gate"]["release_token_present"] = True
        observation["mavros_state"]["armed"] = True
        observation["viewpoint_state"]["state"] = "TAKEOFF"
        observation["mission_boundary"].update({
            "release_token_present": True,
            "t0_latched": True,
            "dangerous_states": ["NAVIGATING", "REFINING", "PICKING"],
        })
        result = evaluate_bootstrap_observation(observation)
        self.assertFalse(result["complete"])
        for reason in (
                "INTERLOCK_RELEASE_TOKEN_PRESENT", "P450_ARMED",
                "VIEWPOINT_MISSION_NOT_IDLE", "T0_LATCHED",
                "MISSION_ACTIVITY_OBSERVED"):
            self.assertIn(reason, result["failure_reasons"])

    def test_historical_path_or_wrong_p450_model_blocks(self):
        observation = successful_observation()
        observation["models"]["names"].remove("p450_D435i_mid360_0")
        observation["historical_path_audit"]["hit_count"] = 1
        result = evaluate_bootstrap_observation(observation)
        self.assertIn("P450_MODEL_MISSING", result["failure_reasons"])
        self.assertIn("HISTORICAL_PATH_HIT", result["failure_reasons"])


class GateHeldBootstrapSupervisorTest(BootstrapTestCase):
    def test_exact_wrapper_is_started_but_release_is_never_written(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            config = self.make_configuration(root)
            backend = FakeBackend()
            report = GateHeldBootstrap(config, backend=backend).run()
            self.assertTrue(report["complete"], report["failure_reasons"])
            self.assertEqual(
                ["prepare", "start", "observe", "teardown"], backend.events)
            self.assertEqual(
                str(WRAPPER.resolve()), backend.context.adapter_command[0])
            self.assertEqual("--scenario-id",
                             backend.context.adapter_command[1])
            self.assertEqual("clear_nominal_side_up",
                             backend.context.adapter_command[2])
            self.assertFalse(backend.context.release_token_path.exists())
            self.assertFalse(backend.context.resume_ack_path.exists())
            written = json.loads(config.evidence_path.read_text())
            self.assertEqual(report, written)

    def test_teardown_failure_blocks_even_after_valid_observation(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            config = self.make_configuration(root)
            backend = FakeBackend(teardown={
                "complete": False,
                "owned_process_count_after": 1,
                "owned_ports_clear": False,
                "fixed_network_ports_clear": False,
            })
            report = GateHeldBootstrap(config, backend=backend).run()
            self.assertFalse(report["complete"])
            self.assertIn("OWNED_TEARDOWN_INCOMPLETE",
                          report["failure_reasons"])

    def test_observation_exception_still_tears_down_and_seals_blocker(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            config = self.make_configuration(root)
            backend = FakeBackend(observe_error=RuntimeError("probe failed"))
            report = GateHeldBootstrap(config, backend=backend).run()
            self.assertEqual(
                ["prepare", "start", "observe", "teardown"], backend.events)
            self.assertFalse(report["complete"])
            self.assertIn("BOOTSTRAP_OBSERVATION_ERROR",
                          report["failure_reasons"])
            self.assertTrue(config.evidence_path.is_file())


class LoaderLogTest(unittest.TestCase):
    def test_loader_scan_detects_only_runtime_loader_failures_and_history(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            clean = root / "clean.log"
            broken = root / "broken.log"
            clean.write_text("Loaded gazebo plugin successfully\n")
            broken.write_text(
                "Failed to load plugin /home/lu/old/libbad.so: "
                "cannot open shared object file\n")
            report = scan_runtime_logs(
                root, forbidden_roots=(pathlib.Path("/home/lu"),))
            self.assertEqual(1, report["loader_log_audit"]["error_count"])
            self.assertEqual(
                1, report["historical_path_audit"]["hit_count"])

    def test_forbidden_policy_declaration_is_not_a_runtime_path_hit(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temporary:
            root = pathlib.Path(temporary)
            declaration = root / "declaration.log"
            usage = root / "usage.log"
            declaration.write_text(
                "env {'P450_HERMETIC_FORBIDDEN_ROOTS': '/home/lu', "
                "'LD_LIBRARY_PATH': '/ssd/lib'}\n")
            usage.write_text(
                "env {'P450_HERMETIC_FORBIDDEN_ROOTS': '/home/lu', "
                "'LD_LIBRARY_PATH': '/home/lu/old/devel/lib'}\n")
            report = scan_runtime_logs(
                root, forbidden_roots=(pathlib.Path('/home/lu'),))
            hits = report["historical_path_audit"]["hits"]
            self.assertEqual(1, len(hits), hits)
            self.assertEqual(str(usage), hits[0]["path"])


class PostSampleProcessAuditTest(unittest.TestCase):
    @staticmethod
    def report(*, gate_state="T", gate_pid=10, payload_pid=20):
        return {
            "complete": True,
            "failure_reasons": [],
            "roles": {
                "preflight_gate": {
                    "pid": gate_pid, "start_time_ticks": 100,
                    "state": gate_state,
                },
            },
            "gzserver_contract": {
                "complete": True,
                "accepted_wrapper": {
                    "pid": 19, "start_time_ticks": 190,
                },
                "accepted_payload": {
                    "pid": payload_pid, "start_time_ticks": 200,
                },
            },
        }

    def test_same_stopped_gate_and_gzserver_identity_passes(self):
        audit = evaluate_post_sample_process_audit(
            self.report(), self.report())
        self.assertTrue(audit["complete"], audit)

    def test_changed_or_resumed_identity_fails_closed(self):
        audit = evaluate_post_sample_process_audit(
            self.report(), self.report(gate_state="S", payload_pid=21))
        self.assertFalse(audit["complete"])
        self.assertIn("PREFLIGHT_GATE_NOT_STABLY_STOPPED",
                      audit["failure_reasons"])
        self.assertIn("GZSERVER_PAYLOAD_IDENTITY_CHANGED",
                      audit["failure_reasons"])


class BootstrapCliTest(unittest.TestCase):
    def test_cli_help_is_available_without_starting_runtime(self):
        script = pathlib.Path(__file__).resolve().parents[1] / (
            "bin/run_infrastructure_bootstrap.py")
        result = subprocess.run(
            ("/usr/bin/python3", str(script), "--help"),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            timeout=5.0, check=False)
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("mission-gated infrastructure bootstrap", result.stdout)


if __name__ == "__main__":
    unittest.main()
