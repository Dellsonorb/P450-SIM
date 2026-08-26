"""Bounded single-trial lifecycle and owned process supervision."""

from __future__ import annotations

import json
import os
import pathlib
import signal
import socket
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, TextIO


class LifecycleError(RuntimeError):
    pass


_NEXT = {
    "CREATED": {"VALIDATED", "FAILED"},
    "VALIDATED": {"PREPARED", "FAILED"},
    "PREPARED": {"STARTING_MASTER", "STARTING_STACK", "FAILED"},
    "STARTING_MASTER": {"STARTING_STACK", "FAILED"},
    "STARTING_STACK": {"READY", "FAILED"},
    "READY": {"RUNNING", "FAILED"},
    "RUNNING": {"TERMINAL", "FAILED"},
    "TERMINAL": {"COLLECTING", "FAILED"},
    "COLLECTING": {"TEARDOWN", "FAILED"},
    "FAILED": {"TEARDOWN"},
    "TEARDOWN": {"VERIFIED", "FAILED"},
    "VERIFIED": {"COMPLETE", "FAILED"},
    "COMPLETE": set(),
}


class LifecycleJournal:
    def __init__(self, path: pathlib.Path):
        self.path = pathlib.Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            raise FileExistsError(self.path)
        self.state = "CREATED"
        self._append("CREATED", "trial lifecycle created")

    def _append(self, state: str, reason: str) -> None:
        row = {
            "state": state,
            "reason": str(reason),
            "wall_time": time.time(),
            "monotonic": time.monotonic(),
        }
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row, sort_keys=True) + "\n")

    def transition(self, state: str, reason: str) -> None:
        if state not in _NEXT.get(self.state, set()):
            raise LifecycleError(f"invalid transition {self.state} -> {state}")
        self.state = state
        self._append(state, reason)

    def fail(self, reason: str) -> None:
        if self.state == "FAILED":
            return
        if "FAILED" not in _NEXT.get(self.state, set()):
            raise LifecycleError(f"cannot fail lifecycle from {self.state}")
        self.transition("FAILED", reason)


_PORT_LOCK = threading.Lock()
_ALLOCATED_PORTS = set()
_PROCESS_ENVIRONMENT_KEYS = (
    "ROS_MASTER_URI", "GAZEBO_MASTER_URI", "ROS_HOME", "ROS_LOG_DIR",
    "ROS_DISTRO", "PATH", "PYTHONPATH", "ROS_PACKAGE_PATH",
    "GAZEBO_MODEL_PATH", "GAZEBO_PLUGIN_PATH", "CMAKE_PREFIX_PATH",
)


def process_group_members(process_group: int):
    """Return live /proc members for a trial-owned POSIX process group."""
    members = []
    proc = pathlib.Path("/proc")
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text(encoding="utf-8")
            command_end = stat.rfind(")")
            if command_end < 0:
                continue
            fields = stat[command_end + 2:].split()
            # fields begin at proc stat field 3: state, ppid, pgrp, session.
            if len(fields) < 4 or int(fields[2]) != int(process_group):
                continue
            members.append({
                "pid": int(entry.name),
                "state": fields[0],
                "ppid": int(fields[1]),
                "process_group": int(fields[2]),
                "session": int(fields[3]),
            })
        except (FileNotFoundError, PermissionError, ProcessLookupError,
                UnicodeDecodeError, ValueError):
            continue
    return sorted(members, key=lambda item: item["pid"])


def process_session_members(session_id: int):
    """Return /proc members owned by one supervised POSIX session."""
    members = []
    proc = pathlib.Path("/proc")
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text(encoding="utf-8")
            command_end = stat.rfind(")")
            if command_end < 0:
                continue
            fields = stat[command_end + 2:].split()
            # fields begin at proc stat field 3: state, ppid, pgrp, session.
            if len(fields) < 4 or int(fields[3]) != int(session_id):
                continue
            members.append({
                "pid": int(entry.name),
                "state": fields[0],
                "ppid": int(fields[1]),
                "process_group": int(fields[2]),
                "session": int(fields[3]),
            })
        except (FileNotFoundError, PermissionError, ProcessLookupError,
                UnicodeDecodeError, ValueError):
            continue
    return sorted(members, key=lambda item: item["pid"])


def _free_port() -> int:
    while True:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as candidate:
            candidate.bind(("127.0.0.1", 0))
            port = int(candidate.getsockname()[1])
        if port not in _ALLOCATED_PORTS:
            _ALLOCATED_PORTS.add(port)
            return port


@dataclass(frozen=True)
class PortBundle:
    ros_master: int
    gazebo_master: int

    @property
    def all_ports(self):
        return (self.ros_master, self.gazebo_master)

    def environment(self) -> Dict[str, str]:
        return {
            "ROS_MASTER_URI": f"http://127.0.0.1:{self.ros_master}",
            "GAZEBO_MASTER_URI": f"http://127.0.0.1:{self.gazebo_master}",
        }

    def as_dict(self):
        return {
            "ros_master": self.ros_master,
            "gazebo_master": self.gazebo_master,
        }


def allocate_port_bundle() -> PortBundle:
    with _PORT_LOCK:
        ports = [_free_port() for _ in range(2)]
    return PortBundle(*ports)


def prepare_trial_directory(path: pathlib.Path) -> pathlib.Path:
    path = pathlib.Path(path)
    path.mkdir(parents=True, exist_ok=False)
    return path


def wait_for_file(path: pathlib.Path, timeout: float,
                  poll_interval: float = 0.05) -> pathlib.Path:
    deadline = time.monotonic() + float(timeout)
    path = pathlib.Path(path)
    while time.monotonic() < deadline:
        if path.is_file() and path.stat().st_size > 0:
            return path
        time.sleep(poll_interval)
    raise TimeoutError(f"timed out waiting for file: {path}")


@dataclass
class ProcessRecord:
    name: str
    command: Sequence[str]
    pid: int
    started_wall_time: float
    log_path: pathlib.Path
    process: subprocess.Popen = field(repr=False)
    log_stream: TextIO = field(repr=False)
    session_id: int
    ended_wall_time: Optional[float] = None
    exit_code: Optional[int] = None
    signals: List[str] = field(default_factory=list)

    @property
    def running(self) -> bool:
        return self.process.poll() is None

    def refresh(self) -> None:
        value = self.process.poll()
        if value is not None and self.exit_code is None:
            self.exit_code = int(value)
            self.ended_wall_time = time.time()

    @property
    def group_members(self):
        return process_group_members(self.pid)

    @property
    def group_running(self) -> bool:
        return bool(self.group_members)

    @property
    def session_members(self):
        return process_session_members(self.session_id)

    @property
    def session_running(self) -> bool:
        return any(item["state"] != "Z" for item in self.session_members)

    def process_group_snapshot(self):
        """Compatibility alias for the complete owned-session snapshot."""
        return self.process_session_snapshot()

    def process_session_snapshot(self):
        snapshot = []
        for member in self.session_members:
            proc = pathlib.Path("/proc") / str(member["pid"])
            try:
                command = [
                    item.decode("utf-8", errors="replace")
                    for item in (proc / "cmdline").read_bytes().split(b"\0")
                    if item
                ]
                raw_environment = {}
                for item in (proc / "environ").read_bytes().split(b"\0"):
                    if b"=" not in item:
                        continue
                    key, value = item.split(b"=", 1)
                    decoded_key = key.decode("utf-8", errors="replace")
                    if decoded_key in _PROCESS_ENVIRONMENT_KEYS:
                        raw_environment[decoded_key] = value.decode(
                            "utf-8", errors="replace")
                executable = os.readlink(proc / "exe")
            except (FileNotFoundError, PermissionError, ProcessLookupError,
                    OSError):
                continue
            snapshot.append({
                **member,
                "command": command,
                "executable": executable,
                "environment": raw_environment,
            })
        return snapshot

    def as_dict(self):
        self.refresh()
        return {
            "name": self.name,
            "command": list(self.command),
            "pid": self.pid,
            "process_group": self.pid,
            "session_id": self.session_id,
            "started_wall_time": self.started_wall_time,
            "ended_wall_time": self.ended_wall_time,
            "exit_code": self.exit_code,
            "signals": list(self.signals),
            "log_path": str(self.log_path),
            "remaining_group_members": self.group_members,
            "remaining_session_members": self.session_members,
        }


class ProcessSupervisor:
    def __init__(self):
        self.records: List[ProcessRecord] = []

    def start(self, name: str, command: Sequence[str], log_path: pathlib.Path,
              environment: Optional[Mapping[str, str]] = None,
              cwd: Optional[pathlib.Path] = None) -> ProcessRecord:
        if not command or any(not isinstance(item, str) or not item for item in command):
            raise ValueError("command must contain non-empty strings")
        log_path = pathlib.Path(log_path)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        stream = log_path.open("ab", buffering=0)
        env = os.environ.copy()
        if environment:
            env.update({str(key): str(value) for key, value in environment.items()})
        try:
            process = subprocess.Popen(
                tuple(command), cwd=str(cwd) if cwd else None, env=env,
                stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                start_new_session=True)
        except Exception:
            stream.close()
            raise
        record = ProcessRecord(
            name=name, command=tuple(command), pid=process.pid,
            started_wall_time=time.time(), log_path=log_path,
            process=process, log_stream=stream, session_id=process.pid)
        self.records.append(record)
        return record

    @staticmethod
    def _signal(records: Iterable[ProcessRecord], signum: signal.Signals) -> None:
        for record in records:
            record.refresh()
            members = [item for item in record.session_members
                       if item["state"] != "Z"]
            if not members:
                continue
            signalled = False
            for process_group in sorted({
                    item["process_group"] for item in members}):
                try:
                    os.killpg(process_group, signum)
                    signalled = True
                except ProcessLookupError:
                    continue
            if signalled:
                record.signals.append(signum.name)
            record.refresh()

    @staticmethod
    def _wait(records: Iterable[ProcessRecord], timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        records = list(records)
        while time.monotonic() < deadline:
            if all(not record.session_running for record in records):
                return True
            time.sleep(0.02)
        return all(not record.session_running for record in records)

    def teardown(self, sigint_grace: float = 5.0,
                 sigterm_grace: float = 3.0,
                 sigkill_grace: float = 1.0):
        running = [record for record in self.records if record.session_running]
        escalation = ((signal.SIGINT, sigint_grace),
                      (signal.SIGTERM, sigterm_grace),
                      (signal.SIGKILL, sigkill_grace))
        for signum, grace in escalation:
            if not running:
                break
            self._signal(running, signum)
            self._wait(running, grace)
            running = [record for record in running if record.session_running]
        for record in self.records:
            try:
                record.process.wait(timeout=0.1)
            except subprocess.TimeoutExpired:
                pass
            record.refresh()
            if not record.log_stream.closed:
                record.log_stream.close()
        return {
            "clean": all(not record.session_running for record in self.records),
            "processes": [record.as_dict() for record in self.records],
        }


def grade_execution(*, mode: str, new_master: bool, owned_processes: bool,
                    clean_teardown: bool, snapshots_complete: bool,
                    repo_clean: bool, infrastructure_complete: bool = True,
                    terminal_contract_passed: bool = True,
                    provenance_complete: bool = True):
    if mode not in ("benchmark", "development"):
        raise ValueError(f"unknown execution mode: {mode}")
    reasons = []
    if mode == "development":
        reasons.append("development_mode")
    if not new_master:
        reasons.append("reused_ros_master")
    if not owned_processes:
        reasons.append("unowned_processes")
    if not clean_teardown:
        reasons.append("unclean_teardown")
    if not snapshots_complete:
        reasons.append("incomplete_runtime_snapshots")
    if not repo_clean:
        reasons.append("dirty_repository_at_launch")
    if not infrastructure_complete:
        reasons.append("infrastructure_incomplete")
    if not provenance_complete:
        reasons.append("incomplete_provenance")
    # Algorithm/task success is a scientific result, not an execution-grade
    # prerequisite. Keep the argument for API compatibility and auditing.
    del terminal_contract_passed
    paper_grade = mode == "benchmark" and not reasons
    return {
        "paper_grade": paper_grade,
        "non_paper_grade": not paper_grade,
        "reasons": reasons,
    }
