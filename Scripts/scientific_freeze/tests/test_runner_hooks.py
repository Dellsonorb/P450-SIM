import json
import hashlib
import pathlib
import signal
import tempfile
import types
import unittest


from hermetic_runtime.atomic import atomic_write_json
from hermetic_runtime.paths import PathPolicy
from hermetic_runtime.process_audit import RuntimeRequirements
from hermetic_runtime.runner_hooks import (
    HookConfiguration,
    RuntimeCheckpoint,
    install_runner_hooks,
)
from tests.test_process_audit import (
    CLEAN_DEVEL,
    GATE,
    GZSERVER_PAYLOAD,
    PAPER_ROOT,
    PX4,
    REPO,
    RUNTIME,
    TRIAL,
    WORLD,
    base_environment,
    snapshot,
    valid_snapshots,
)


def requirements():
    return RuntimeRequirements(
        ros_master_uri="http://127.0.0.1:32101",
        gazebo_master_uri="http://127.0.0.1:32102",
        runtime_root=RUNTIME,
        trial_dir=TRIAL,
        repo_root=REPO,
        clean_devel=CLEAN_DEVEL,
        px4_executable=PX4,
        stable_world=WORLD,
        gate_target=GATE,
    )


def path_policy():
    return PathPolicy(
        project_root=PAPER_ROOT,
        system_roots=(pathlib.Path("/opt/ros/noetic"),
                      pathlib.Path("/usr"), pathlib.Path("/lib")),
        forbidden_roots=(pathlib.Path("/home/lu/navCarProject_ws"),),
    )


class RuntimeCheckpointTest(unittest.TestCase):
    def test_two_audits_write_immutable_evidence_and_token_before_release(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            root = pathlib.Path(temp)
            sentinel = root / "interlock-stopped.json"
            runtime_evidence = root / "runtime-environment.json"
            trial_evidence = root / "trial/runtime-environment.json"
            release_token = root / "interlock-release.json"
            trial_release_token = root / "trial/interlock-release.json"
            resume_ack = root / "interlock-resume.json"
            trial_resume_ack = root / "trial/interlock-resume.json"
            atomic_write_json(sentinel, {
                "schema_version": 1,
                "state": "ABOUT_TO_SIGSTOP",
                "pid": 107,
                "start_time_ticks": 5107,
                "target": str(GATE),
                "challenge_nonce": "b" * 64,
            }, overwrite=False)

            def simulate_resumed_gate(pid, sig):
                self.assertTrue(runtime_evidence.is_file())
                self.assertTrue(release_token.is_file())
                token = json.loads(release_token.read_text(encoding="utf-8"))
                audit_sha = hashlib.sha256(
                    runtime_evidence.read_bytes()).hexdigest()
                token_sha = hashlib.sha256(
                    release_token.read_bytes()).hexdigest()
                atomic_write_json(resume_ack, {
                    "schema_version": 1,
                    "state": "RESUME_VALIDATED",
                    "pid": pid,
                    "start_time_ticks": 5107,
                    "target": str(GATE),
                    "challenge_nonce": "b" * 64,
                    "runtime_audit_sha256": audit_sha,
                    "release_token_sha256": token_sha,
                    "checks": {"all": True},
                }, overwrite=False)
                events.append((pid, sig))

            checkpoint = RuntimeCheckpoint(
                requirements=requirements(), path_policy=path_policy(),
                sentinel_path=sentinel,
                runtime_evidence_path=runtime_evidence,
                trial_evidence_path=trial_evidence,
                release_token_path=release_token,
                trial_release_token_path=trial_release_token,
                resume_ack_path=resume_ack,
                trial_resume_ack_path=trial_resume_ack,
                proc_collector=valid_snapshots,
                signal_sender=simulate_resumed_gate,
                resume_timeout=0.2,
            )
            first = checkpoint.first_audit()
            self.assertTrue(first["complete"])
            self.assertEqual([], events)
            report = checkpoint.release()
            self.assertEqual([(107, signal.SIGCONT)], events)
            immutable_sha = hashlib.sha256(
                runtime_evidence.read_bytes()).hexdigest()
            self.assertEqual(
                json.loads(runtime_evidence.read_text(encoding="utf-8")),
                json.loads(trial_evidence.read_text(encoding="utf-8")),
            )
            self.assertEqual(
                json.loads(release_token.read_text(encoding="utf-8")),
                json.loads(trial_release_token.read_text(encoding="utf-8")),
            )
            self.assertEqual(
                json.loads(resume_ack.read_text(encoding="utf-8")),
                json.loads(trial_resume_ack.read_text(encoding="utf-8")),
            )
            self.assertEqual(
                immutable_sha,
                hashlib.sha256(runtime_evidence.read_bytes()).hexdigest())
            with self.assertRaises(FileExistsError):
                atomic_write_json(runtime_evidence, {"changed": True},
                                  overwrite=False)
        self.assertTrue(report["complete"])
        self.assertTrue(report["resume_acknowledgement"]["complete"])
        self.assertEqual(3, report["gate_identity_chain"]["count"])

    def test_second_audit_identity_mismatch_is_blocked_and_never_released(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            root = pathlib.Path(temp)
            sentinel = root / "interlock-stopped.json"
            atomic_write_json(sentinel, {
                "state": "ABOUT_TO_SIGSTOP", "pid": 107,
                "start_time_ticks": 5107, "target": str(GATE),
                "challenge_nonce": "c" * 64,
            }, overwrite=False)
            calls = {"count": 0}

            def changing_processes():
                calls["count"] += 1
                processes = valid_snapshots()
                if calls["count"] == 2:
                    processes[-1] = dict(
                        processes[-1], start_time_ticks=999999)
                return processes

            checkpoint = RuntimeCheckpoint(
                requirements=requirements(), path_policy=path_policy(),
                sentinel_path=sentinel,
                runtime_evidence_path=root / "runtime.json",
                trial_evidence_path=root / "trial/runtime.json",
                release_token_path=root / "release.json",
                trial_release_token_path=root / "trial/release.json",
                resume_ack_path=root / "resume.json",
                trial_resume_ack_path=root / "trial/resume.json",
                proc_collector=changing_processes,
                signal_sender=lambda pid, sig: events.append((pid, sig)),
            )
            checkpoint.first_audit()
            with self.assertRaisesRegex(RuntimeError, "runtime audit blocked"):
                checkpoint.release()
            blocked = json.loads(
                (root / "runtime.json").read_text(encoding="utf-8"))
        self.assertFalse(blocked["complete"])
        self.assertIn("GATE_IDENTITY_CHAIN_MISMATCH",
                      blocked["failure_reasons"])
        self.assertEqual([], events)

    def test_host_wide_foreign_payload_blocks_runner_first_audit(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            root = pathlib.Path(temp)
            sentinel = root / "interlock-stopped.json"
            atomic_write_json(sentinel, {
                "state": "ABOUT_TO_SIGSTOP", "pid": 107,
                "start_time_ticks": 5107, "target": str(GATE),
                "challenge_nonce": "d" * 64,
            }, overwrite=False)
            stale_environment = base_environment()
            stale_environment["ROS_MASTER_URI"] = "http://127.0.0.1:11311"
            stale = snapshot(
                900, ["gzserver", "/tmp/stale-world.sdf"],
                GZSERVER_PAYLOAD, environment=stale_environment)

            checkpoint = RuntimeCheckpoint(
                requirements=requirements(), path_policy=path_policy(),
                sentinel_path=sentinel,
                runtime_evidence_path=root / "runtime.json",
                trial_evidence_path=root / "trial/runtime.json",
                release_token_path=root / "release.json",
                trial_release_token_path=root / "trial/release.json",
                resume_ack_path=root / "resume.json",
                trial_resume_ack_path=root / "trial/resume.json",
                proc_collector=lambda: valid_snapshots() + [stale],
                signal_sender=lambda pid, sig: events.append((pid, sig)),
            )
            with self.assertRaisesRegex(
                    RuntimeError, "FOREIGN_GZSERVER_PAYLOAD"):
                checkpoint.first_audit()
            blocked = json.loads(
                (root / "runtime.json").read_text(encoding="utf-8"))
        self.assertIn("FOREIGN_GZSERVER_PAYLOAD",
                      blocked["failure_reasons"])
        self.assertEqual(8, blocked["process_filter"]["all_process_count"])
        self.assertEqual(7, blocked["process_filter"]["selected_process_count"])
        self.assertEqual([], events)

    def test_two_audits_require_wrapper_and_payload_identity_stability(self):
        for contract_key, snapshot_index in (
                ("gzserver_wrapper", 1), ("gzserver_payload", 2)):
            with self.subTest(contract_key=contract_key), \
                    tempfile.TemporaryDirectory(
                        dir=str(PAPER_ROOT / "workspaces")) as temp:
                root = pathlib.Path(temp)
                sentinel = root / "interlock-stopped.json"
                atomic_write_json(sentinel, {
                    "state": "ABOUT_TO_SIGSTOP", "pid": 107,
                    "start_time_ticks": 5107, "target": str(GATE),
                    "challenge_nonce": "e" * 64,
                }, overwrite=False)
                calls = {"count": 0}

                def changing_processes():
                    calls["count"] += 1
                    processes = valid_snapshots()
                    if calls["count"] == 2:
                        processes[snapshot_index] = dict(
                            processes[snapshot_index],
                            start_time_ticks=(
                                processes[snapshot_index][
                                    "start_time_ticks"] + 1))
                    return processes

                checkpoint = RuntimeCheckpoint(
                    requirements=requirements(), path_policy=path_policy(),
                    sentinel_path=sentinel,
                    runtime_evidence_path=root / "runtime.json",
                    trial_evidence_path=root / "trial/runtime.json",
                    release_token_path=root / "release.json",
                    trial_release_token_path=root / "trial/release.json",
                    resume_ack_path=root / "resume.json",
                    trial_resume_ack_path=root / "trial/resume.json",
                    proc_collector=changing_processes,
                    signal_sender=lambda pid, sig: self.fail(
                        "unstable Gazebo identity must never be released"),
                )
                checkpoint.first_audit()
                with self.assertRaisesRegex(
                        RuntimeError, "CRITICAL_PROCESS_IDENTITY_CHANGED"):
                    checkpoint.release()
                blocked = json.loads(
                    (root / "runtime.json").read_text(encoding="utf-8"))
                self.assertFalse(blocked["critical_identity_stability"][
                    "checks"][contract_key])


class RunnerHookTest(unittest.TestCase):
    def _assert_adapter_command_rejected(self, command_factory):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            root = pathlib.Path(temp)
            preflight = root / "preflight.json"
            atomic_write_json(preflight, {"complete": True}, overwrite=False)
            repo_root = root / "repo"
            expected = repo_root / "frozen-wrapper.bash"
            expected.parent.mkdir(parents=True)
            expected.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            expected.chmod(0o755)
            outside = root / "outside-wrapper.bash"
            outside.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            outside.chmod(0o755)
            command = command_factory(repo_root, expected, outside)

            class FakeProcessRecord:
                name = "task_aware_frozen_baseline"

                def __init__(self):
                    self.command = (str(command), "--flag")

                def process_group_snapshot(self):
                    events.append("original_snapshot")
                    return [{"pid": 55}]

            lifecycle = types.SimpleNamespace(
                _PROCESS_ENVIRONMENT_KEYS=(), ProcessRecord=FakeProcessRecord)

            def prepare(path):
                pathlib.Path(path).mkdir()
                return pathlib.Path(path)

            runner = types.SimpleNamespace(
                prepare_trial_directory=prepare,
                _wait_for_terminal=lambda *args, **kwargs: events.append(
                    "original_wait"))

            class Checkpoint:
                def first_audit(self):
                    events.append("first_audit")
                    return {"complete": True}

                def release(self):
                    events.append("release")
                    return {"complete": True}

            configuration = HookConfiguration(
                preflight_path=preflight,
                adapter_name="task_aware_frozen_baseline",
                checkpoint_factory=lambda trial, snapshot: (
                    events.append("checkpoint_factory") or Checkpoint()),
                canonical_repo_root=repo_root,
                expected_adapter_path=expected,
            )
            install_runner_hooks(runner, lifecycle, configuration)
            runner.prepare_trial_directory(root / "trial")
            with self.assertRaisesRegex(RuntimeError, "adapter command"):
                FakeProcessRecord().process_group_snapshot()
            with self.assertRaisesRegex(
                    RuntimeError, "before hermetic first audit"):
                runner._wait_for_terminal()

        self.assertEqual(["original_snapshot"], events)

    def test_snapshot_only_first_audits_and_wait_entry_releases_once(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            root = pathlib.Path(temp)
            preflight = root / "preflight.json"
            startup_probe = root / "startup-probe.json"
            atomic_write_json(preflight, {
                "complete": True, "historical_path_hit_count": 0,
            }, overwrite=False)
            atomic_write_json(startup_probe, {
                "complete": True, "hook_loaded": True,
            }, overwrite=False)
            repo_root = root / "repo"
            adapter_path = (
                repo_root / "Modules/system_baseline_freeze/scripts" /
                "run_baseline_smoke.bash")
            adapter_path.parent.mkdir(parents=True)
            adapter_path.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            adapter_path.chmod(0o755)

            class FakeProcessRecord:
                def __init__(self, name, command):
                    self.name = name
                    self.command = tuple(command)

                def process_group_snapshot(self):
                    events.append("original_snapshot")
                    return [{"pid": 55}]

            lifecycle = types.SimpleNamespace(
                _PROCESS_ENVIRONMENT_KEYS=("PATH",),
                ProcessRecord=FakeProcessRecord,
            )

            def prepare(path):
                path.mkdir()
                events.append("prepared")
                return path

            def wait_for_terminal(*args):
                events.append(("original_wait", args))
                return "waited"

            runner = types.SimpleNamespace(
                prepare_trial_directory=prepare,
                _wait_for_terminal=wait_for_terminal)

            class Checkpoint:
                def first_audit(self):
                    events.append("first_audit")
                    return {"complete": True}

                def release(self):
                    events.append("released")
                    return {"complete": True}

            configuration = HookConfiguration(
                preflight_path=preflight,
                adapter_name="task_aware_frozen_baseline",
                checkpoint_factory=lambda trial_dir, snapshot: (
                    events.append(("factory", trial_dir, snapshot)) or
                    Checkpoint()),
                canonical_repo_root=repo_root,
                expected_adapter_path=adapter_path,
                additional_json_evidence={
                    "startup-hook-probe.json": startup_probe,
                },
            )
            install_runner_hooks(runner, lifecycle, configuration)
            trial_dir = runner.prepare_trial_directory(root / "trial")
            self.assertTrue((trial_dir / "environment-preflight.json").is_file())
            self.assertTrue((trial_dir / "startup-hook-probe.json").is_file())
            record = FakeProcessRecord(
                "task_aware_frozen_baseline", (str(adapter_path), "--flag"))
            first = record.process_group_snapshot()
            second = record.process_group_snapshot()
            self.assertNotIn("released", events)
            waited = runner._wait_for_terminal("record", "result", "accept", 1.0)

        self.assertEqual([{"pid": 55}], first)
        self.assertEqual([{"pid": 55}], second)
        self.assertEqual("waited", waited)
        self.assertEqual(1, events.count("first_audit"))
        self.assertEqual(1, events.count("released"))
        self.assertLess(events.index("prepared"), events.index("first_audit"))
        self.assertLess(events.index("first_audit"), events.index("released"))
        self.assertLess(events.index("released"), next(
            index for index, event in enumerate(events)
            if isinstance(event, tuple) and event[0] == "original_wait"))
        self.assertIn("LD_LIBRARY_PATH", lifecycle._PROCESS_ENVIRONMENT_KEYS)
        self.assertIn("P450_HERMETIC_RUNTIME_ROOT",
                      lifecycle._PROCESS_ENVIRONMENT_KEYS)
        for key in (
                "P450_HERMETIC_PAPER_ROOT", "P450_HERMETIC_TOOLS_ROOT",
                "P450_INTERLOCK_SENTINEL", "P450_INTERLOCK_RELEASE_TOKEN",
                "P450_INTERLOCK_RESUME_ACK", "P450_RUNTIME_AUDIT_PATH"):
            self.assertIn(key, lifecycle._PROCESS_ENVIRONMENT_KEYS)

    def test_adapter_command_outside_canonical_repo_fails_before_checkpoint(self):
        self._assert_adapter_command_rejected(
            lambda repo_root, expected, outside: outside)

    def test_adapter_command_symlink_escape_fails_before_checkpoint(self):
        def escaped(repo_root, expected, outside):
            link = repo_root / "escaped-wrapper.bash"
            link.symlink_to(outside)
            return link

        self._assert_adapter_command_rejected(escaped)

    def test_relative_adapter_command_fails_before_checkpoint(self):
        self._assert_adapter_command_rejected(
            lambda repo_root, expected, outside: pathlib.Path(
                "frozen-wrapper.bash"))

    def test_incomplete_preflight_refuses_hook_installation(self):
        with tempfile.TemporaryDirectory() as temp:
            root = pathlib.Path(temp)
            preflight = root / "preflight.json"
            atomic_write_json(preflight, {"complete": False}, overwrite=False)
            runner = types.SimpleNamespace(prepare_trial_directory=lambda path: path)
            lifecycle = types.SimpleNamespace(
                _PROCESS_ENVIRONMENT_KEYS=(), ProcessRecord=type("R", (), {}))
            with self.assertRaisesRegex(RuntimeError, "preflight is incomplete"):
                install_runner_hooks(
                    runner, lifecycle,
                    HookConfiguration(
                        preflight_path=preflight,
                        adapter_name="task_aware_frozen_baseline",
                        checkpoint_factory=lambda trial, snapshot: None,
                    ),
                )


if __name__ == "__main__":
    unittest.main()
