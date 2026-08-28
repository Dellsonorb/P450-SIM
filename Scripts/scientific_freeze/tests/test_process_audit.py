import json
import os
import pathlib
import signal
import tempfile
import unittest


from hermetic_runtime.paths import PathPolicy
from hermetic_runtime.process_audit import (
    AuditInterlock,
    RuntimeRequirements,
    audit_runtime_processes,
    classify_process,
    filter_trial_processes,
    read_proc_snapshot,
)


PAPER_ROOT = pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")
REPO = PAPER_ROOT / "source/P450-SIM"
RUNTIME = PAPER_ROOT / "workspaces/runtime/trial-unique"
TRIAL = PAPER_ROOT / "artifacts/smoke/trial-unique"
CLEAN_DEVEL = PAPER_ROOT / "workspaces/clean-6809c15/devel"
PX4 = PAPER_ROOT / "workspaces/dependencies/px4/build/amovlab_sitl_default/bin/px4"
WORLD = TRIAL / "raw/world-stable.sdf"
GATE = CLEAN_DEVEL / "lib/aerial_ground_bridge/shared_world_preflight_gate.py"
GZSERVER_WRAPPER = pathlib.Path("/opt/ros/noetic/lib/gazebo_ros/gzserver")
GZSERVER_WRAPPER_EXECUTABLE = pathlib.Path(os.path.realpath("/bin/sh"))
GZSERVER_PAYLOAD = pathlib.Path(os.path.realpath("/usr/bin/gzserver"))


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


def base_environment():
    return {
        "ROS_MASTER_URI": "http://127.0.0.1:32101",
        "GAZEBO_MASTER_URI": "http://127.0.0.1:32102",
        "HOME": str(RUNTIME / "home"),
        "ROS_HOME": str(RUNTIME / "ros-home"),
        "ROS_LOG_DIR": str(RUNTIME / "ros-log"),
        "P450_HERMETIC_RUNTIME_ROOT": str(RUNTIME),
        "P450_HERMETIC_REPO_ROOT": str(REPO),
        "P450_PX4_ROOT": str(PX4.parents[3]),
        "PATH": "/opt/ros/noetic/bin:/usr/bin",
        "PYTHONPATH": (
            str(CLEAN_DEVEL / "lib/python3/dist-packages") +
            ":/opt/ros/noetic/lib/python3/dist-packages"
        ),
    }


def snapshot(pid, command, executable, *, state="S", environment=None,
             cwd=REPO, mappings=None, ppid=1, process_group=None,
             session=None, start_time_ticks=None):
    return {
        "pid": pid,
        "start_time_ticks": (
            5000 + pid if start_time_ticks is None else start_time_ticks),
        "state": state,
        "ppid": ppid,
        "process_group": pid if process_group is None else process_group,
        "session": pid if session is None else session,
        "command": [str(item) for item in command],
        "executable": str(executable),
        "cwd": str(cwd),
        "environment": dict(environment or base_environment()),
        "mapped_files": list(mappings or [
            "/usr/lib/x86_64-linux-gnu/libc.so.6",
            str(REPO / "devel/lib/libfrozen.so"),
        ]),
    }


def valid_snapshots():
    return [
        snapshot(101, ["/usr/bin/python3", "/opt/ros/noetic/bin/roscore",
                       "-p", "32101"], "/usr/bin/python3"),
        snapshot(102, ["/bin/sh", str(GZSERVER_WRAPPER), "-e", "ode",
                       str(WORLD)], GZSERVER_WRAPPER_EXECUTABLE, ppid=101,
                 process_group=102, session=102),
        snapshot(103, ["gzserver", "-e", "ode", str(WORLD)],
                 GZSERVER_PAYLOAD, ppid=102, process_group=102, session=102),
        snapshot(104, [str(PX4), "-s", "etc/init.d-posix/rcS"], PX4),
        snapshot(105, ["/opt/ros/noetic/lib/mavros/mavros_node",
                       "__name:=mavros"],
                 "/opt/ros/noetic/lib/mavros/mavros_node"),
        snapshot(106, ["/usr/bin/python3", str(
            CLEAN_DEVEL / "lib/system_baseline_freeze/"
            "baseline_trial_orchestrator.py")], "/usr/bin/python3"),
        snapshot(107, ["/usr/bin/python3", str(GATE)], "/usr/bin/python3",
                 state="T"),
    ]


class ProcessRoleTest(unittest.TestCase):
    def setUp(self):
        self.policy = PathPolicy(
            project_root=PAPER_ROOT,
            system_roots=(pathlib.Path("/opt/ros/noetic"),
                          pathlib.Path("/usr"), pathlib.Path("/lib")),
            forbidden_roots=(pathlib.Path("/home/lu/navCarProject_ws"),
                             pathlib.Path("/home/lu/catkin_ws")),
        )

    def test_requirements_record_canonical_wrapper_and_payload_realpath(self):
        expected = requirements()
        self.assertEqual(GZSERVER_WRAPPER, expected.gzserver_wrapper)
        self.assertEqual(
            GZSERVER_WRAPPER_EXECUTABLE,
            expected.gzserver_wrapper_executable)
        self.assertEqual(GZSERVER_PAYLOAD, expected.gzserver_payload)

    def test_matches_payload_role_but_does_not_count_wrapper_as_role(self):
        actual = [classify_process(item, requirements())
                  for item in valid_snapshots()]
        self.assertEqual(
            ["roscore_master", None, "gzserver", "px4", "mavros",
             "orchestrator", "preflight_gate"],
            actual,
        )

    def test_similar_substrings_do_not_match_critical_roles(self):
        impostor = snapshot(
            200,
            ["/usr/bin/python3", "/tmp/not_shared_world_preflight_gate.py.bak"],
            "/usr/bin/python3",
        )
        self.assertIsNone(classify_process(impostor, requirements()))

    def test_complete_runtime_audit_records_identity_and_zero_history_hits(self):
        report = audit_runtime_processes(
            valid_snapshots(), requirements(), self.policy)
        self.assertTrue(report["complete"])
        self.assertEqual([], report["forbidden_hits"])
        self.assertEqual(
            {"gzserver", "mavros", "orchestrator", "preflight_gate",
             "px4", "roscore_master"},
            set(report["roles"]),
        )
        self.assertEqual("T", report["roles"]["preflight_gate"]["state"])
        self.assertEqual(5107, report["roles"]["preflight_gate"][
            "start_time_ticks"])
        contract = report["gzserver_contract"]
        self.assertTrue(contract["complete"])
        self.assertEqual([102], [item["pid"] for item in
                                contract["wrapper_candidates"]])
        self.assertEqual([103], [item["pid"] for item in
                                contract["payload_candidates"]])
        self.assertEqual(102, contract["accepted_wrapper"]["pid"])
        self.assertEqual(103, contract["accepted_payload"]["pid"])
        self.assertNotIn("gzserver", report["duplicate_roles"])

    def test_two_native_payloads_fail_and_preserve_every_candidate_snapshot(self):
        processes = valid_snapshots()
        processes.append(snapshot(
            203, ["gzserver", "-e", "ode", str(WORLD)],
            GZSERVER_PAYLOAD, ppid=102, process_group=102, session=102))
        report = audit_runtime_processes(
            processes, requirements(), self.policy,
            all_processes=processes)
        self.assertFalse(report["complete"])
        self.assertIn("FOREIGN_GZSERVER_PAYLOAD", report["failure_reasons"])
        self.assertEqual(
            [103, 203],
            [item["pid"] for item in
             report["gzserver_contract"]["payload_candidates"]])
        self.assertEqual(
            [103, 203],
            [item["pid"] for item in
             report["gzserver_contract"]["host_payload_candidates"]])

    def test_missing_or_duplicate_wrapper_fails_and_preserves_candidates(self):
        base = valid_snapshots()
        missing = audit_runtime_processes(
            [item for item in base if item["pid"] != 102],
            requirements(), self.policy)
        self.assertFalse(missing["complete"])
        self.assertIn("MISSING_GZSERVER_WRAPPER",
                      missing["failure_reasons"])

        duplicate_processes = valid_snapshots()
        duplicate_processes.append(snapshot(
            202, ["/bin/sh", str(GZSERVER_WRAPPER), "-e", "ode",
                  str(WORLD)], "/usr/bin/dash", ppid=101,
            process_group=102, session=102))
        duplicate = audit_runtime_processes(
            duplicate_processes, requirements(), self.policy)
        self.assertFalse(duplicate["complete"])
        self.assertIn("DUPLICATE_GZSERVER_WRAPPER",
                      duplicate["failure_reasons"])
        self.assertEqual(
            [102, 202], [item["pid"] for item in
                        duplicate["gzserver_contract"][
                            "wrapper_candidates"]])

    def test_missing_payload_makes_logical_gzserver_contract_incomplete(self):
        processes = [
            item for item in valid_snapshots() if item["pid"] != 103]
        report = audit_runtime_processes(
            processes, requirements(), self.policy)
        self.assertFalse(report["gzserver_contract"]["complete"])
        self.assertIn("MISSING_GZSERVER_PAYLOAD",
                      report["failure_reasons"])

    def test_foreign_stale_native_payload_blocks_host_wide_audit(self):
        processes = valid_snapshots()
        stale_environment = base_environment()
        stale_environment["ROS_MASTER_URI"] = "http://127.0.0.1:11311"
        stale = snapshot(
            900, ["gzserver", "/tmp/stale-world.sdf"], GZSERVER_PAYLOAD,
            environment=stale_environment)
        report = audit_runtime_processes(
            processes, requirements(), self.policy,
            all_processes=processes + [stale])
        self.assertFalse(report["complete"])
        self.assertIn("FOREIGN_GZSERVER_PAYLOAD", report["failure_reasons"])
        self.assertEqual(
            [900], [item["pid"] for item in
                    report["gzserver_contract"]["foreign_payloads"]])

    def test_gzserver_text_in_argv_never_establishes_payload_identity(self):
        processes = valid_snapshots()
        processes.append(snapshot(
            204, ["/usr/bin/gzserver", str(WORLD)], "/usr/bin/python3"))
        report = audit_runtime_processes(
            processes, requirements(), self.policy,
            all_processes=processes)
        self.assertTrue(report["complete"], report["failure_reasons"])
        self.assertEqual(
            [103], [item["pid"] for item in
                    report["gzserver_contract"]["payload_candidates"]])

    def test_wrapper_script_text_in_python_argv_never_establishes_wrapper(self):
        processes = valid_snapshots()
        processes[1] = snapshot(
            102, ["/usr/bin/python3", str(GZSERVER_WRAPPER), str(WORLD)],
            "/usr/bin/python3", ppid=101, process_group=102, session=102)
        report = audit_runtime_processes(
            processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn("MISSING_GZSERVER_WRAPPER", report["failure_reasons"])
        self.assertEqual(
            [], report["gzserver_contract"]["wrapper_candidates"])

    def test_broken_gzserver_payload_ancestry_fails_closed(self):
        processes = valid_snapshots()
        processes[2] = dict(processes[2], ppid=999)
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn(
            "GZSERVER_PAYLOAD_ANCESTRY_MISMATCH", report["failure_reasons"])
        self.assertFalse(report["gzserver_contract"]["ancestry"][
            "reached_wrapper"])

    def test_gzserver_ancestry_cycle_fails_closed_without_looping(self):
        processes = valid_snapshots()
        processes[2] = dict(processes[2], ppid=103)
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn(
            "GZSERVER_PAYLOAD_ANCESTRY_MISMATCH", report["failure_reasons"])
        self.assertTrue(report["gzserver_contract"]["ancestry"][
            "cycle_detected"])

    def test_gzserver_process_group_mismatch_fails_closed(self):
        processes = valid_snapshots()
        processes[2] = dict(processes[2], process_group=777)
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn(
            "GZSERVER_PROCESS_GROUP_MISMATCH", report["failure_reasons"])

    def test_gzserver_session_mismatch_fails_closed(self):
        processes = valid_snapshots()
        processes[2] = dict(processes[2], session=777)
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn("GZSERVER_SESSION_MISMATCH", report["failure_reasons"])

    def test_gzserver_wrapper_must_start_no_later_than_payload(self):
        processes = valid_snapshots()
        processes[1] = dict(processes[1], start_time_ticks=9000)
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn("GZSERVER_START_ORDER_MISMATCH",
                      report["failure_reasons"])

    def test_wrong_px4_binary_and_historical_mapping_fail_closed(self):
        processes = valid_snapshots()
        processes[3] = snapshot(
            104, ["/home/lu/navCarProject_ws/PX4/build/bin/px4"],
            "/home/lu/navCarProject_ws/PX4/build/bin/px4",
            mappings=["/home/lu/navCarProject_ws/devel/lib/libold.so"],
        )
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn("px4", report["missing_roles"])
        self.assertGreaterEqual(len(report["forbidden_hits"]), 1)

    def test_roscore_master_port_must_match_private_master_uri(self):
        processes = valid_snapshots()
        processes[0] = snapshot(
            101, ["/usr/bin/python3", "/opt/ros/noetic/bin/roscore",
                  "-p", "11311"], "/usr/bin/python3")
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn(
            "ROSCORE_MASTER_PORT_MISMATCH", report["failure_reasons"])

    def test_trial_raw_ros_logs_are_allowed_but_home_remains_runtime_only(self):
        processes = valid_snapshots()
        for process in processes:
            process["environment"]["ROS_HOME"] = str(
                TRIAL / "raw/ros-home")
            process["environment"]["ROS_LOG_DIR"] = str(
                TRIAL / "raw/ros-log")
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertTrue(report["complete"])
        processes[2]["environment"]["HOME"] = str(
            TRIAL / "raw/home")
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn("gzserver:RUNTIME_PATH_MISMATCH:HOME",
                      report["failure_reasons"])

    def test_filters_unrelated_processes_by_private_master_and_runtime_marker(self):
        processes = valid_snapshots()
        unrelated = dict(processes[0], pid=900, start_time_ticks=5900)
        unrelated["environment"] = dict(unrelated["environment"])
        unrelated["environment"]["ROS_MASTER_URI"] = (
            "http://127.0.0.1:11311")
        no_marker = dict(processes[0], pid=901, start_time_ticks=5901)
        no_marker["environment"] = dict(no_marker["environment"])
        del no_marker["environment"]["P450_HERMETIC_RUNTIME_ROOT"]
        filtered = filter_trial_processes(
            processes + [unrelated, no_marker], requirements())
        self.assertEqual(
            [item["pid"] for item in processes],
            [item["pid"] for item in filtered],
        )

    def test_running_gate_and_duplicate_role_fail_closed(self):
        processes = valid_snapshots()
        processes[-1] = dict(processes[-1], state="S")
        processes.append(dict(processes[0], pid=301, start_time_ticks=5301))
        report = audit_runtime_processes(processes, requirements(), self.policy)
        self.assertFalse(report["complete"])
        self.assertIn("roscore_master", report["duplicate_roles"])
        self.assertIn("PREFLIGHT_GATE_NOT_STOPPED", report["failure_reasons"])


class ProcReaderTest(unittest.TestCase):
    def test_reads_identity_environment_cwd_and_mappings_from_fake_proc(self):
        with tempfile.TemporaryDirectory() as temp:
            proc_root = pathlib.Path(temp)
            process = proc_root / "777"
            process.mkdir()
            after_command = [
                "S", "1", "777", "777", "0", "0", "0", "0", "0", "0",
                "0", "0", "0", "0", "0", "0", "1", "0", "0", "98765",
                "0", "0", "0",
            ]
            (process / "stat").write_text(
                "777 (name with spaces) " + " ".join(after_command),
                encoding="utf-8")
            (process / "cmdline").write_bytes(b"/usr/bin/gzserver\0world.sdf\0")
            (process / "environ").write_bytes(
                b"ROS_MASTER_URI=http://127.0.0.1:32101\0SECRET=nope\0")
            (process / "maps").write_text(
                "00400000-00452000 r-xp 00000000 08:01 1 /usr/bin/gzserver\n"
                "7f000000-7f010000 rw-p 00000000 00:00 0 [heap]\n",
                encoding="utf-8")
            (process / "exe").symlink_to("/usr/bin/gzserver")
            (process / "cwd").symlink_to(str(REPO))
            result = read_proc_snapshot(
                777, proc_root=proc_root,
                environment_keys=("ROS_MASTER_URI",))
        self.assertEqual(98765, result["start_time_ticks"])
        self.assertEqual(["/usr/bin/gzserver", "world.sdf"], result["command"])
        self.assertEqual(
            {"ROS_MASTER_URI": "http://127.0.0.1:32101"},
            result["environment"],
        )
        self.assertEqual(["/usr/bin/gzserver"], result["mapped_files"])


class AuditInterlockTest(unittest.TestCase):
    def test_writes_evidence_before_releasing_exact_stopped_gate(self):
        events = []
        payloads = []
        controller = AuditInterlock(
            requirements=requirements(),
            path_policy=PathPolicy(
                project_root=PAPER_ROOT,
                system_roots=(pathlib.Path("/opt/ros/noetic"),
                              pathlib.Path("/usr"), pathlib.Path("/lib")),
                forbidden_roots=(pathlib.Path("/home/lu/navCarProject_ws"),),
            ),
            evidence_writer=lambda payload: (
                events.append("write"), payloads.append(payload)),
            signal_sender=lambda pid, sig: events.append(("signal", pid, sig)),
        )
        report = controller.audit_and_release(valid_snapshots())
        self.assertTrue(report["complete"])
        self.assertEqual("RELEASED", controller.state)
        self.assertEqual("write", events[0])
        self.assertEqual(("signal", 107, signal.SIGCONT), events[1])
        self.assertEqual("EVIDENCE_WRITTEN", payloads[0]["interlock_state"])

    def test_failed_audit_writes_blocked_evidence_and_never_releases(self):
        events = []
        processes = valid_snapshots()
        processes.pop(3)
        controller = AuditInterlock(
            requirements=requirements(),
            path_policy=PathPolicy(
                project_root=PAPER_ROOT,
                system_roots=(pathlib.Path("/opt/ros/noetic"),
                              pathlib.Path("/usr"), pathlib.Path("/lib")),
                forbidden_roots=(),
            ),
            evidence_writer=lambda payload: events.append(("write", payload)),
            signal_sender=lambda pid, sig: events.append(("signal", pid, sig)),
        )
        report = controller.audit_and_release(processes)
        self.assertFalse(report["complete"])
        self.assertEqual("BLOCKED", controller.state)
        self.assertEqual("write", events[0][0])
        self.assertFalse(any(item[0] == "signal" for item in events))


if __name__ == "__main__":
    unittest.main()
