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
_NEXT_PX4_INSTANCE = 20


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
    mavros_udp: int
    px4_mavlink: int
    px4_instance: int

    @property
    def all_ports(self):
        return (self.ros_master, self.gazebo_master, self.mavros_udp,
                self.px4_mavlink)

    def environment(self) -> Dict[str, str]:
        return {
            "ROS_MASTER_URI": f"http://127.0.0.1:{self.ros_master}",
            "GAZEBO_MASTER_URI": f"http://127.0.0.1:{self.gazebo_master}",
            "MAVROS_UDP_PORT": str(self.mavros_udp),
            "PX4_MAVLINK_PORT": str(self.px4_mavlink),
            "PX4_INSTANCE": str(self.px4_instance),
        }

    def as_dict(self):
        return {
            "ros_master": self.ros_master,
            "gazebo_master": self.gazebo_master,
            "mavros_udp": self.mavros_udp,
            "px4_mavlink": self.px4_mavlink,
            "px4_instance": self.px4_instance,
        }


def allocate_port_bundle() -> PortBundle:
    global _NEXT_PX4_INSTANCE
    with _PORT_LOCK:
        ports = [_free_port() for _ in range(4)]
        instance = _NEXT_PX4_INSTANCE
        _NEXT_PX4_INSTANCE += 1
    return PortBundle(*ports, px4_instance=instance)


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

    def as_dict(self):
        self.refresh()
        return {
            "name": self.name,
            "command": list(self.command),
            "pid": self.pid,
            "process_group": self.pid,
            "started_wall_time": self.started_wall_time,
            "ended_wall_time": self.ended_wall_time,
            "exit_code": self.exit_code,
            "signals": list(self.signals),
            "log_path": str(self.log_path),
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
            process=process, log_stream=stream)
        self.records.append(record)
        return record

    @staticmethod
    def _signal(records: Iterable[ProcessRecord], signum: signal.Signals) -> None:
        for record in records:
            record.refresh()
            if not record.running:
                continue
            try:
                os.killpg(record.pid, signum)
                record.signals.append(signum.name)
            except ProcessLookupError:
                record.refresh()

    @staticmethod
    def _wait(records: Iterable[ProcessRecord], timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        records = list(records)
        while time.monotonic() < deadline:
            if all(not record.running for record in records):
                return True
            time.sleep(0.02)
        return all(not record.running for record in records)

    def teardown(self, sigint_grace: float = 5.0,
                 sigterm_grace: float = 3.0,
                 sigkill_grace: float = 1.0):
        running = [record for record in self.records if record.running]
        escalation = ((signal.SIGINT, sigint_grace),
                      (signal.SIGTERM, sigterm_grace),
                      (signal.SIGKILL, sigkill_grace))
        for signum, grace in escalation:
            if not running:
                break
            self._signal(running, signum)
            self._wait(running, grace)
            running = [record for record in running if record.running]
        for record in self.records:
            try:
                record.process.wait(timeout=0.1)
            except subprocess.TimeoutExpired:
                pass
            record.refresh()
            if not record.log_stream.closed:
                record.log_stream.close()
        return {
            "clean": all(not record.running for record in self.records),
            "processes": [record.as_dict() for record in self.records],
        }


def grade_execution(*, mode: str, new_master: bool, owned_processes: bool,
                    clean_teardown: bool, snapshots_complete: bool,
                    repo_clean: bool):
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
    paper_grade = mode == "benchmark" and not reasons
    return {
        "paper_grade": paper_grade,
        "non_paper_grade": not paper_grade,
        "reasons": reasons,
    }
