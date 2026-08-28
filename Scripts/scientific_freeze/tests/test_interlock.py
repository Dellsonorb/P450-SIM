import json
import hashlib
import pathlib
import signal
import tempfile
import unittest


from hermetic_runtime.interlock import arm_interlock
from hermetic_runtime.atomic import atomic_write_json


PAPER_ROOT = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")
RUNTIME = PAPER_ROOT / "workspaces/runtime/t1"
TARGET = (
    PAPER_ROOT / "workspaces/clean-6809c15/devel/lib/"
    "aerial_ground_bridge/shared_world_preflight_gate.py"
)


class PreExecutionInterlockTest(unittest.TestCase):
    def environment(self, sentinel):
        sentinel_path = pathlib.Path(sentinel)
        root = (sentinel_path.parent.parent if
                sentinel_path.parent.name == "audit" else
                sentinel_path.parent)
        return {
            "P450_INTERLOCK_TARGET": str(TARGET),
            "P450_INTERLOCK_SENTINEL": str(sentinel),
            "P450_HERMETIC_RUNTIME_ROOT": str(RUNTIME),
            "P450_HERMETIC_CLEAN_DEVEL": str(
                PAPER_ROOT / "workspaces/clean-6809c15/devel"),
            "P450_RUNTIME_AUDIT_PATH": str(
                root / "audit/runtime-environment.json"),
            "P450_INTERLOCK_RELEASE_TOKEN": str(
                root / "audit/interlock-release.json"),
            "P450_INTERLOCK_RESUME_ACK": str(
                root / "audit/interlock-resume.json"),
        }

    def test_exact_target_writes_identity_before_sigstop(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            sentinel = pathlib.Path(temp) / "audit/interlock.json"
            environment = self.environment(sentinel)
            environment["P450_HERMETIC_RUNTIME_ROOT"] = temp

            def simulated_auditor(pid, sig):
                self.assertEqual(signal.SIGSTOP, sig)
                sentinel_payload = json.loads(
                    sentinel.read_text(encoding="utf-8"))
                audit_path = pathlib.Path(
                    environment["P450_RUNTIME_AUDIT_PATH"])
                atomic_write_json(audit_path, {
                    "complete": True,
                    "gate_identity": {
                        "pid": pid, "start_time_ticks": 99881,
                        "target": str(TARGET),
                    },
                }, overwrite=False)
                digest = lambda path: hashlib.sha256(
                    pathlib.Path(path).read_bytes()).hexdigest()
                atomic_write_json(pathlib.Path(
                    environment["P450_INTERLOCK_RELEASE_TOKEN"]), {
                    "state": "RELEASE_AUTHORIZED",
                    "pid": pid,
                    "start_time_ticks": 99881,
                    "target": str(TARGET),
                    "challenge_nonce": sentinel_payload["challenge_nonce"],
                    "sentinel_sha256": digest(sentinel),
                    "runtime_audit_sha256": digest(audit_path),
                    "token_nonce": "a" * 64,
                }, overwrite=False)
                events.append((pid, sig))

            result = arm_interlock(
                argv=(str(TARGET), "__name:=m2_shared_world_preflight_gate"),
                environment=environment,
                pid=4321,
                identity_reader=lambda pid: {
                    "pid": pid, "start_time_ticks": 99881,
                    "state": "R", "command": [str(TARGET)],
                },
                signal_sender=simulated_auditor,
            )
            payload = json.loads(sentinel.read_text(encoding="utf-8"))
            resume = json.loads(pathlib.Path(
                environment["P450_INTERLOCK_RESUME_ACK"]).read_text(
                    encoding="utf-8"))
        self.assertTrue(result["armed"])
        self.assertEqual([(4321, signal.SIGSTOP)], events)
        self.assertEqual(4321, payload["pid"])
        self.assertEqual(99881, payload["start_time_ticks"])
        self.assertEqual("ABOUT_TO_SIGSTOP", payload["state"])
        self.assertEqual(str(TARGET), payload["target"])
        self.assertEqual(64, len(payload["challenge_nonce"]))
        self.assertTrue(result["resume_validated"])
        self.assertEqual("RESUME_VALIDATED", resume["state"])
        self.assertEqual(99881, resume["start_time_ticks"])

    def test_missing_release_token_fails_resume_validation(self):
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            sentinel = pathlib.Path(temp) / "audit/interlock.json"
            environment = self.environment(sentinel)
            environment["P450_HERMETIC_RUNTIME_ROOT"] = temp
            with self.assertRaisesRegex(RuntimeError, "release token"):
                arm_interlock(
                    argv=(str(TARGET),), environment=environment, pid=4321,
                    identity_reader=lambda pid: {
                        "pid": pid, "start_time_ticks": 99881,
                        "state": "R", "command": [str(TARGET)],
                    },
                    signal_sender=lambda pid, sig: None,
                )

    def test_non_target_and_similar_basename_are_inert(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            sentinel = pathlib.Path(temp) / "interlock.json"
            result = arm_interlock(
                argv=(str(TARGET) + ".bak",),
                environment={
                    **self.environment(sentinel),
                    "P450_HERMETIC_RUNTIME_ROOT": temp,
                },
                pid=123,
                signal_sender=lambda pid, sig: events.append((pid, sig)),
            )
            self.assertFalse(sentinel.exists())
        self.assertEqual({"armed": False, "reason": "NOT_EXACT_TARGET"}, result)
        self.assertEqual([], events)

    def test_target_or_sentinel_outside_approved_roots_fail_before_signal(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            environment = self.environment(pathlib.Path("/tmp/interlock.json"))
            environment["P450_HERMETIC_RUNTIME_ROOT"] = temp
            with self.assertRaises(RuntimeError):
                arm_interlock(
                    argv=(str(TARGET),), environment=environment, pid=123,
                    signal_sender=lambda pid, sig: events.append((pid, sig)),
                )
        self.assertEqual([], events)

    def test_existing_sentinel_blocks_duplicate_arm(self):
        events = []
        with tempfile.TemporaryDirectory(
                dir=str(PAPER_ROOT / "workspaces")) as temp:
            sentinel = pathlib.Path(temp) / "interlock.json"
            sentinel.write_text("{}\n", encoding="utf-8")
            environment = self.environment(sentinel)
            environment["P450_HERMETIC_RUNTIME_ROOT"] = temp
            with self.assertRaises(FileExistsError):
                arm_interlock(
                    argv=(str(TARGET),), environment=environment, pid=123,
                    signal_sender=lambda pid, sig: events.append((pid, sig)),
                )
        self.assertEqual([], events)


if __name__ == "__main__":
    unittest.main()
