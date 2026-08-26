#!/usr/bin/env python3
import json
import os
import pathlib
import sys
import tempfile
import time
import unittest

from paper_benchmark.lifecycle import (
    LifecycleError,
    LifecycleJournal,
    ProcessSupervisor,
    allocate_port_bundle,
    grade_execution,
    prepare_trial_directory,
    wait_for_file,
)


FIXTURE = pathlib.Path(__file__).parent / "fixtures" / "terminal_child.py"
ORPHAN_FIXTURE = pathlib.Path(__file__).parent / "fixtures" / "orphan_child.py"
NESTED_GROUP_FIXTURE = (
    pathlib.Path(__file__).parent / "fixtures" / "nested_process_group.py")
DETACHED_SESSION_FIXTURE = (
    pathlib.Path(__file__).parent / "fixtures" / "detached_session_child.py")


class LifecycleTest(unittest.TestCase):
    def test_journal_enforces_state_order_and_writes_jsonl(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "lifecycle.jsonl"
            journal = LifecycleJournal(path)
            for state in ("VALIDATED", "PREPARED", "STARTING_MASTER",
                          "STARTING_STACK", "READY", "RUNNING", "TERMINAL",
                          "COLLECTING", "TEARDOWN", "VERIFIED", "COMPLETE"):
                journal.transition(state, state.lower())
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(rows[0]["state"], "CREATED")
            self.assertEqual(rows[-1]["state"], "COMPLETE")
            self.assertTrue(all("wall_time" in row and "monotonic" in row
                                for row in rows))
            with self.assertRaises(LifecycleError):
                journal.transition("RUNNING", "invalid backwards transition")

    def test_failure_can_transition_to_teardown(self):
        with tempfile.TemporaryDirectory() as directory:
            journal = LifecycleJournal(pathlib.Path(directory) / "states.jsonl")
            journal.transition("VALIDATED", "ok")
            journal.fail("input disappeared")
            journal.transition("TEARDOWN", "mandatory cleanup")
            self.assertEqual(journal.state, "TEARDOWN")

    def test_trial_directory_must_be_new(self):
        with tempfile.TemporaryDirectory() as directory:
            target = pathlib.Path(directory) / "trial"
            prepare_trial_directory(target)
            with self.assertRaises(FileExistsError):
                prepare_trial_directory(target)

    def test_allocated_port_bundle_is_unique_and_has_explicit_uris(self):
        first = allocate_port_bundle()
        second = allocate_port_bundle()
        self.assertEqual(len(set(first.all_ports)), len(first.all_ports))
        self.assertTrue(set(first.all_ports).isdisjoint(second.all_ports))
        environment = first.environment()
        self.assertEqual(environment["ROS_MASTER_URI"],
                         f"http://127.0.0.1:{first.ros_master}")
        self.assertEqual(environment["GAZEBO_MASTER_URI"],
                         f"http://127.0.0.1:{first.gazebo_master}")
        self.assertEqual(set(environment), {"ROS_MASTER_URI", "GAZEBO_MASTER_URI"})

    def test_real_process_is_interrupted_and_reaped(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            terminal = root / "terminal.json"
            supervisor = ProcessSupervisor()
            record = supervisor.start(
                "fixture", (sys.executable, str(FIXTURE), str(terminal)),
                root / "child.log")
            wait_for_file(terminal, timeout=2.0)
            self.assertTrue(record.running)
            teardown = supervisor.teardown(sigint_grace=1.0,
                                             sigterm_grace=0.5,
                                             sigkill_grace=0.5)
            self.assertTrue(teardown["clean"])
            self.assertFalse(record.running)
            with self.assertRaises(ProcessLookupError):
                os.kill(record.pid, 0)

    def test_process_group_snapshot_records_actual_allowlisted_environment(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            terminal = root / "terminal.json"
            supervisor = ProcessSupervisor()
            record = supervisor.start(
                "fixture", (sys.executable, str(FIXTURE), str(terminal)),
                root / "child.log",
                environment={"ROS_MASTER_URI": "http://127.0.0.1:43210",
                             "S1_PRIVATE_SECRET": "must-not-be-recorded"})
            try:
                wait_for_file(terminal, timeout=2.0)
                snapshot = record.process_group_snapshot()
                leader = next(item for item in snapshot
                              if item["pid"] == record.pid)
                self.assertEqual(
                    leader["environment"]["ROS_MASTER_URI"],
                    "http://127.0.0.1:43210")
                self.assertNotIn("S1_PRIVATE_SECRET", leader["environment"])
                self.assertTrue(leader["command"])
            finally:
                supervisor.teardown(sigint_grace=0.5)

    def test_teardown_kills_same_group_child_after_wrapper_exits(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            pid_file = root / "child.pid"
            supervisor = ProcessSupervisor()
            record = supervisor.start(
                "orphan_fixture",
                (sys.executable, str(ORPHAN_FIXTURE), str(pid_file)),
                root / "orphan.log")
            wait_for_file(pid_file, timeout=2.0)
            child_pid = int(pid_file.read_text())
            record.process.wait(timeout=2.0)
            self.assertFalse(record.running)
            try:
                teardown = supervisor.teardown(
                    sigint_grace=0.2, sigterm_grace=0.2,
                    sigkill_grace=0.5)
                self.assertTrue(teardown["clean"])
                with self.assertRaises(ProcessLookupError):
                    os.kill(child_pid, 0)
            finally:
                try:
                    os.kill(child_pid, 9)
                except ProcessLookupError:
                    pass

    def test_snapshot_and_teardown_cover_nested_process_groups(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            pid_file = root / "timeout.pid"
            supervisor = ProcessSupervisor()
            record = supervisor.start(
                "nested_group_fixture",
                (sys.executable, str(NESTED_GROUP_FIXTURE), str(pid_file)),
                root / "nested.log")
            wait_for_file(pid_file, timeout=2.0)
            timeout_pid = int(pid_file.read_text())
            try:
                snapshot = record.process_session_snapshot()
                self.assertGreaterEqual(len(snapshot), 3)
                self.assertGreater(
                    len({item["process_group"] for item in snapshot}), 1)
                self.assertIn(timeout_pid,
                              {item["pid"] for item in snapshot})
                teardown = supervisor.teardown(
                    sigint_grace=0.2, sigterm_grace=0.2,
                    sigkill_grace=0.5)
                self.assertTrue(teardown["clean"])
                self.assertEqual(record.session_members, [])
                with self.assertRaises(ProcessLookupError):
                    os.kill(timeout_pid, 0)
            finally:
                try:
                    os.killpg(timeout_pid, 9)
                except ProcessLookupError:
                    pass

    def test_lineage_teardown_covers_child_that_creates_a_new_session(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            pid_file = root / "detached.pid"
            supervisor = ProcessSupervisor()
            record = supervisor.start(
                "detached_session_fixture",
                (sys.executable, str(DETACHED_SESSION_FIXTURE), str(pid_file)),
                root / "detached.log")
            wait_for_file(pid_file, timeout=2.0)
            child_pid = int(pid_file.read_text())
            record.process.wait(timeout=2.0)
            self.assertFalse(record.running)
            try:
                snapshot = record.process_lineage_snapshot()
                child = next(item for item in snapshot
                             if item["pid"] == child_pid)
                self.assertNotEqual(child["session"], record.session_id)
                teardown = supervisor.teardown(
                    sigint_grace=0.2, sigterm_grace=0.2,
                    sigkill_grace=0.5)
                self.assertTrue(teardown["clean"])
                self.assertEqual(record.lineage_members, [])
                with self.assertRaises(ProcessLookupError):
                    os.kill(child_pid, 0)
            finally:
                try:
                    os.kill(child_pid, 9)
                except ProcessLookupError:
                    pass

    def test_wait_timeout_is_bounded(self):
        started = time.monotonic()
        with self.assertRaises(TimeoutError):
            wait_for_file(pathlib.Path("/definitely/missing/s1-terminal"),
                          timeout=0.05, poll_interval=0.01)
        self.assertLess(time.monotonic() - started, 0.5)

    def test_development_can_never_be_paper_grade(self):
        grade = grade_execution(
            mode="development", new_master=False, owned_processes=False,
            clean_teardown=True, snapshots_complete=True, repo_clean=True)
        self.assertFalse(grade["paper_grade"])
        self.assertTrue(grade["non_paper_grade"])
        self.assertIn("development_mode", grade["reasons"])

    def test_benchmark_requires_all_isolation_evidence(self):
        passing = grade_execution(
            mode="benchmark", new_master=True, owned_processes=True,
            clean_teardown=True, snapshots_complete=True, repo_clean=True)
        self.assertTrue(passing["paper_grade"])
        failing = grade_execution(
            mode="benchmark", new_master=True, owned_processes=True,
            clean_teardown=False, snapshots_complete=True, repo_clean=True)
        self.assertFalse(failing["paper_grade"])
        self.assertIn("unclean_teardown", failing["reasons"])

    def test_benchmark_grade_requires_infrastructure_not_task_success(self):
        grade = grade_execution(
            mode="benchmark", new_master=True, owned_processes=True,
            clean_teardown=True, snapshots_complete=True, repo_clean=True,
            infrastructure_complete=True, terminal_contract_passed=False)
        self.assertTrue(grade["paper_grade"])
        self.assertNotIn("terminal_contract_failed", grade["reasons"])
        grade = grade_execution(
            mode="benchmark", new_master=True, owned_processes=True,
            clean_teardown=True, snapshots_complete=True, repo_clean=True,
            infrastructure_complete=False, terminal_contract_passed=True)
        self.assertFalse(grade["paper_grade"])
        self.assertIn("infrastructure_incomplete", grade["reasons"])

    def test_benchmark_grade_requires_complete_provenance(self):
        grade = grade_execution(
            mode="benchmark", new_master=True, owned_processes=True,
            clean_teardown=True, snapshots_complete=True, repo_clean=True,
            infrastructure_complete=True, provenance_complete=False)
        self.assertFalse(grade["paper_grade"])
        self.assertIn("incomplete_provenance", grade["reasons"])


if __name__ == "__main__":
    unittest.main()
