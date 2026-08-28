"""Linux /proc identity audit and pre-t0 release interlock."""

from __future__ import annotations

import os
import pathlib
import signal
import time
import urllib.parse
from dataclasses import dataclass
from typing import Callable, Iterable, Mapping, Optional, Sequence

from .paths import PathPolicy, audit_environment_paths


PROCESS_ENVIRONMENT_KEYS = (
    "ROS_MASTER_URI", "GAZEBO_MASTER_URI", "ROS_HOME", "ROS_LOG_DIR",
    "ROS_DISTRO", "PATH", "PYTHONPATH", "ROS_PACKAGE_PATH",
    "CMAKE_PREFIX_PATH", "LD_LIBRARY_PATH", "GAZEBO_MODEL_PATH",
    "GAZEBO_PLUGIN_PATH", "GAZEBO_RESOURCE_PATH",
    "GAZEBO_MODEL_DATABASE_URI", "HOME", "XDG_CACHE_HOME", "TMPDIR",
    "GAZEBO_LOG_PATH", "PYTHONUSERBASE", "PYTHONPYCACHEPREFIX",
    "P450_HERMETIC_RUNTIME_ROOT", "P450_HERMETIC_REPO_ROOT",
    "P450_HERMETIC_CLEAN_DEVEL", "P450_PX4_ROOT",
    "P450_FROZEN_RUNTIME_ROOT", "P450_PROMETHEUS_ROOT",
    "P450_SENSOR_OVERLAY_ROOT", "P450_SENSOR_OVERLAY_DEVEL",
    "P450_GROUND_AUTHORITY", "P450_GROUND_NOETIC_SOURCE",
    "P450_LEGACY_MODULES", "P450_INTERLOCK_TARGET",
    "P450_HERMETIC_PAPER_ROOT", "P450_HERMETIC_TOOLS_ROOT",
    "P450_INTERLOCK_SENTINEL", "P450_INTERLOCK_RELEASE_TOKEN",
    "P450_INTERLOCK_RESUME_ACK", "P450_RUNTIME_AUDIT_PATH",
    "P450_ENVIRONMENT_PREFLIGHT",
    "PAPER_BENCHMARK_PROCESS_OWNER",
)

_COLON_PATH_KEYS = (
    "PATH", "PYTHONPATH", "ROS_PACKAGE_PATH", "CMAKE_PREFIX_PATH",
    "LD_LIBRARY_PATH", "GAZEBO_MODEL_PATH", "GAZEBO_PLUGIN_PATH",
    "GAZEBO_RESOURCE_PATH",
)
_SCALAR_PATH_KEYS = (
    "HOME", "ROS_HOME", "ROS_LOG_DIR", "XDG_CACHE_HOME", "TMPDIR",
    "GAZEBO_LOG_PATH", "PYTHONUSERBASE", "PYTHONPYCACHEPREFIX",
    "P450_HERMETIC_RUNTIME_ROOT", "P450_HERMETIC_REPO_ROOT",
    "P450_HERMETIC_CLEAN_DEVEL", "P450_PX4_ROOT",
    "P450_FROZEN_RUNTIME_ROOT", "P450_PROMETHEUS_ROOT",
    "P450_SENSOR_OVERLAY_ROOT", "P450_SENSOR_OVERLAY_DEVEL",
    "P450_GROUND_AUTHORITY", "P450_GROUND_NOETIC_SOURCE",
    "P450_LEGACY_MODULES", "P450_INTERLOCK_TARGET",
    "P450_HERMETIC_PAPER_ROOT", "P450_HERMETIC_TOOLS_ROOT",
    "P450_INTERLOCK_SENTINEL", "P450_INTERLOCK_RELEASE_TOKEN",
    "P450_INTERLOCK_RESUME_ACK", "P450_RUNTIME_AUDIT_PATH",
    "P450_ENVIRONMENT_PREFLIGHT",
)
_REQUIRED_ROLES = (
    "roscore_master", "gzserver", "px4", "mavros",
    "orchestrator", "preflight_gate",
)
_CANONICAL_GZSERVER_WRAPPER = pathlib.Path(
    "/opt/ros/noetic/lib/gazebo_ros/gzserver")
_CANONICAL_GZSERVER_WRAPPER_EXECUTABLE = pathlib.Path("/bin/sh")
_CANONICAL_GZSERVER_PAYLOAD = pathlib.Path("/usr/bin/gzserver")


@dataclass(frozen=True)
class RuntimeRequirements:
    ros_master_uri: str
    gazebo_master_uri: str
    runtime_root: pathlib.Path
    trial_dir: pathlib.Path
    repo_root: pathlib.Path
    clean_devel: pathlib.Path
    px4_executable: pathlib.Path
    stable_world: pathlib.Path
    gate_target: pathlib.Path
    gzserver_wrapper: pathlib.Path = _CANONICAL_GZSERVER_WRAPPER
    gzserver_wrapper_executable: pathlib.Path = (
        _CANONICAL_GZSERVER_WRAPPER_EXECUTABLE)
    gzserver_payload: pathlib.Path = _CANONICAL_GZSERVER_PAYLOAD
    required_roles: Sequence[str] = _REQUIRED_ROLES

    def __post_init__(self) -> None:
        for field_name in (
                "runtime_root", "trial_dir", "repo_root", "clean_devel",
                "px4_executable", "stable_world", "gate_target",
                "gzserver_wrapper", "gzserver_wrapper_executable",
                "gzserver_payload"):
            object.__setattr__(
                self, field_name,
                pathlib.Path(os.path.realpath(str(getattr(self, field_name)))))


def _decode_null_map(raw: bytes):
    values = {}
    for entry in raw.split(b"\0"):
        if b"=" not in entry:
            continue
        key, value = entry.split(b"=", 1)
        values[key.decode("utf-8", errors="replace")] = value.decode(
            "utf-8", errors="replace")
    return values


def read_proc_snapshot(pid: int, *, proc_root: pathlib.Path = pathlib.Path("/proc"),
                       environment_keys: Sequence[str] =
                       PROCESS_ENVIRONMENT_KEYS):
    """Read one PID as a PID/start-ticks identity; raise if it disappeared."""
    root = pathlib.Path(proc_root) / str(int(pid))
    stat = (root / "stat").read_text(encoding="utf-8")
    command_end = stat.rfind(")")
    if command_end < 0:
        raise ValueError(f"invalid proc stat for pid {pid}")
    fields = stat[command_end + 2:].split()
    if len(fields) < 20:
        raise ValueError(f"truncated proc stat for pid {pid}")
    command = [
        item.decode("utf-8", errors="replace")
        for item in (root / "cmdline").read_bytes().split(b"\0") if item
    ]
    raw_environment = _decode_null_map((root / "environ").read_bytes())
    environment = {
        key: raw_environment[key] for key in environment_keys
        if key in raw_environment
    }
    mappings = []
    for line in (root / "maps").read_text(
            encoding="utf-8", errors="replace").splitlines():
        parts = line.split(maxsplit=5)
        if len(parts) == 6 and parts[5].startswith("/"):
            path = parts[5]
            if path.endswith(" (deleted)"):
                path = path[:-10]
            if path not in mappings:
                mappings.append(path)
    return {
        "pid": int(pid),
        "state": fields[0],
        "ppid": int(fields[1]),
        "process_group": int(fields[2]),
        "session": int(fields[3]),
        "start_time_ticks": int(fields[19]),
        "command": command,
        "executable": os.readlink(root / "exe"),
        "cwd": os.readlink(root / "cwd"),
        "environment": environment,
        "mapped_files": mappings,
    }


def collect_proc_snapshots(*, proc_root: pathlib.Path = pathlib.Path("/proc"),
                           environment_keys: Sequence[str] =
                           PROCESS_ENVIRONMENT_KEYS):
    snapshots = []
    for entry in pathlib.Path(proc_root).iterdir():
        if not entry.name.isdigit():
            continue
        try:
            snapshots.append(read_proc_snapshot(
                int(entry.name), proc_root=proc_root,
                environment_keys=environment_keys))
        except (FileNotFoundError, PermissionError, ProcessLookupError,
                OSError, UnicodeDecodeError, ValueError):
            continue
    return sorted(snapshots, key=lambda item: item["pid"])


def filter_trial_processes(processes: Iterable[Mapping[str, object]],
                           requirements: RuntimeRequirements):
    """Select only processes carrying this runtime marker and private master."""
    selected = []
    for process in processes:
        environment = process.get("environment", {}) or {}
        if (environment.get("P450_HERMETIC_RUNTIME_ROOT") ==
                str(requirements.runtime_root) and
                environment.get("ROS_MASTER_URI") ==
                requirements.ros_master_uri and
                environment.get("GAZEBO_MASTER_URI") ==
                requirements.gazebo_master_uri):
            selected.append(process)
    return sorted(selected, key=lambda item: int(item["pid"]))


def _resolved_argument(command: Sequence[str], target: pathlib.Path) -> bool:
    target_string = str(target)
    return any(
        value.startswith("/") and os.path.realpath(value) == target_string
        for value in command
    )


def _has_exact_basename(command: Sequence[str], executable: str,
                        basename: str) -> bool:
    candidates = [executable] + list(command[:2])
    return any(pathlib.PurePath(item).name == basename for item in candidates)


def _is_gzserver_wrapper(process: Mapping[str, object],
                         requirements: RuntimeRequirements) -> bool:
    command = tuple(str(item) for item in process.get("command", ()))
    executable = str(process.get("executable", ""))
    return (
        os.path.realpath(executable) ==
        str(requirements.gzserver_wrapper_executable) and
        _resolved_argument(command[:2], requirements.gzserver_wrapper) and
        _resolved_argument(command, requirements.stable_world)
    )


def _is_gzserver_payload(process: Mapping[str, object],
                         requirements: RuntimeRequirements, *,
                         require_world: bool = True) -> bool:
    executable = str(process.get("executable", ""))
    if os.path.realpath(executable) != str(requirements.gzserver_payload):
        return False
    if not require_world:
        return True
    command = tuple(str(item) for item in process.get("command", ()))
    return _resolved_argument(command, requirements.stable_world)


def classify_process(process: Mapping[str, object],
                     requirements: RuntimeRequirements) -> Optional[str]:
    command = tuple(str(item) for item in process.get("command", ()))
    executable = str(process.get("executable", ""))
    if _resolved_argument(command[:2], pathlib.Path("/opt/ros/noetic/bin/roscore")):
        # ROS Noetic embeds rosmaster in the roscore Python process; there is
        # no independently auditable rosmaster PID in the normal launch path.
        return "roscore_master"
    if _is_gzserver_payload(process, requirements):
        return "gzserver"
    if (os.path.realpath(executable) == str(requirements.px4_executable) and
            _resolved_argument(command[:1], requirements.px4_executable)):
        return "px4"
    if _has_exact_basename(command, executable, "mavros_node"):
        return "mavros"
    orchestrator = next((
        item for item in command[:2]
        if pathlib.PurePath(item).name == "baseline_trial_orchestrator.py"
    ), None)
    if orchestrator is not None:
        resolved = pathlib.Path(os.path.realpath(orchestrator))
        if (str(resolved).startswith(str(requirements.clean_devel) + os.sep) or
                str(resolved).startswith(str(requirements.repo_root) + os.sep)):
            return "orchestrator"
    if (_has_exact_basename(command, executable,
                            requirements.gate_target.name) and
            _resolved_argument(command[:2], requirements.gate_target)):
        return "preflight_gate"
    return None


def _historical_hits(processes: Iterable[Mapping[str, object]],
                     policy: PathPolicy):
    hits = []
    forbidden = tuple(str(path) for path in policy.forbidden_roots)
    for process in processes:
        pid = process.get("pid")
        sources = []
        sources.extend(("command", value)
                       for value in process.get("command", ()))
        sources.append(("executable", process.get("executable", "")))
        sources.append(("cwd", process.get("cwd", "")))
        sources.extend((f"environment.{key}", value)
                       for key, value in
                       (process.get("environment", {}) or {}).items())
        sources.extend(("mapped_files", value)
                       for value in process.get("mapped_files", ()))
        for source, raw_value in sources:
            value = str(raw_value)
            for root in forbidden:
                if value == root or value.startswith(root + os.sep) or root in value:
                    hits.append({
                        "pid": pid, "source": source, "value": value,
                        "forbidden_root": root,
                    })
    return hits


def _process_identity(process: Optional[Mapping[str, object]]):
    if process is None:
        return None
    try:
        return (int(process["pid"]), int(process["start_time_ticks"]))
    except (KeyError, TypeError, ValueError):
        return None


def _identity_record(process: Mapping[str, object]):
    return {
        "pid": process.get("pid"),
        "start_time_ticks": process.get("start_time_ticks"),
        "ppid": process.get("ppid"),
    }


def _payload_ancestry(processes: Sequence[Mapping[str, object]],
                      wrapper: Optional[Mapping[str, object]],
                      payload: Optional[Mapping[str, object]]):
    result = {
        "complete": False,
        "reached_wrapper": False,
        "cycle_detected": False,
        "missing_parent_pid": None,
        "ambiguous_parent_pid": None,
        "chain": [],
    }
    wrapper_identity = _process_identity(wrapper)
    payload_identity = _process_identity(payload)
    if wrapper_identity is None or payload_identity is None:
        return result

    by_pid = {}
    for process in processes:
        try:
            pid = int(process["pid"])
        except (KeyError, TypeError, ValueError):
            continue
        by_pid.setdefault(pid, []).append(process)

    current = payload
    visited = {payload_identity}
    result["chain"].append(_identity_record(payload))
    while True:
        try:
            parent_pid = int(current["ppid"])
        except (KeyError, TypeError, ValueError):
            result["missing_parent_pid"] = current.get("ppid")
            break
        parents = by_pid.get(parent_pid, ())
        if not parents:
            result["missing_parent_pid"] = parent_pid
            break
        if len(parents) != 1:
            result["ambiguous_parent_pid"] = parent_pid
            break
        parent = parents[0]
        parent_identity = _process_identity(parent)
        result["chain"].append(_identity_record(parent))
        if parent_identity is None:
            result["ambiguous_parent_pid"] = parent_pid
            break
        if parent_identity in visited:
            result["cycle_detected"] = True
            break
        if parent_identity == wrapper_identity:
            result["reached_wrapper"] = True
            break
        visited.add(parent_identity)
        current = parent

    result["complete"] = (
        result["reached_wrapper"] and not result["cycle_detected"] and
        result["missing_parent_pid"] is None and
        result["ambiguous_parent_pid"] is None)
    return result


def _same_nonzero_integer(left: Mapping[str, object],
                          right: Mapping[str, object], key: str) -> bool:
    try:
        left_value = int(left[key])
        right_value = int(right[key])
    except (KeyError, TypeError, ValueError):
        return False
    return left_value != 0 and left_value == right_value


def _wrapper_started_first(wrapper: Mapping[str, object],
                           payload: Mapping[str, object]) -> bool:
    try:
        return (int(wrapper["start_time_ticks"]) <=
                int(payload["start_time_ticks"]))
    except (KeyError, TypeError, ValueError):
        return False


def _gzserver_contract(
        processes: Sequence[Mapping[str, object]],
        all_processes: Sequence[Mapping[str, object]],
        requirements: RuntimeRequirements):
    wrapper_candidates = sorted(
        (dict(process) for process in processes
         if _is_gzserver_wrapper(process, requirements)),
        key=lambda item: int(item["pid"]))
    payload_candidates = sorted(
        (dict(process) for process in processes
         if _is_gzserver_payload(process, requirements)),
        key=lambda item: int(item["pid"]))
    host_payload_candidates = sorted(
        (dict(process) for process in all_processes
         if _is_gzserver_payload(
             process, requirements, require_world=False)),
        key=lambda item: int(item["pid"]))
    accepted_wrapper = (
        wrapper_candidates[0] if len(wrapper_candidates) == 1 else None)
    accepted_payload = (
        payload_candidates[0] if len(payload_candidates) == 1 else None)
    accepted_payload_identity = _process_identity(accepted_payload)
    foreign_payloads = [
        process for process in host_payload_candidates
        if (_process_identity(process) != accepted_payload_identity or
            accepted_payload_identity is None)
    ]

    ancestry = _payload_ancestry(
        processes, accepted_wrapper, accepted_payload)
    same_process_group = False
    same_session = False
    start_order = False
    if accepted_wrapper is not None and accepted_payload is not None:
        same_process_group = _same_nonzero_integer(
            accepted_wrapper, accepted_payload, "process_group")
        same_session = _same_nonzero_integer(
            accepted_wrapper, accepted_payload, "session")
        start_order = _wrapper_started_first(
            accepted_wrapper, accepted_payload)

    reasons = []
    if not wrapper_candidates:
        reasons.append("MISSING_GZSERVER_WRAPPER")
    elif len(wrapper_candidates) > 1:
        reasons.append("DUPLICATE_GZSERVER_WRAPPER")
    if not payload_candidates:
        reasons.append("MISSING_GZSERVER_PAYLOAD")
    elif len(payload_candidates) > 1:
        reasons.append("DUPLICATE_GZSERVER_PAYLOAD")
    if accepted_wrapper is not None and accepted_payload is not None:
        if not ancestry["complete"]:
            reasons.append("GZSERVER_PAYLOAD_ANCESTRY_MISMATCH")
        if not same_process_group:
            reasons.append("GZSERVER_PROCESS_GROUP_MISMATCH")
        if not same_session:
            reasons.append("GZSERVER_SESSION_MISMATCH")
        if not start_order:
            reasons.append("GZSERVER_START_ORDER_MISMATCH")
    if foreign_payloads:
        reasons.append("FOREIGN_GZSERVER_PAYLOAD")
    reasons = sorted(set(reasons))
    return {
        "complete": not reasons,
        "failure_reasons": reasons,
        "expected_wrapper": str(requirements.gzserver_wrapper),
        "expected_wrapper_executable_realpath": str(
            requirements.gzserver_wrapper_executable),
        "expected_payload_realpath": str(requirements.gzserver_payload),
        "expected_stable_world": str(requirements.stable_world),
        "wrapper_candidates": wrapper_candidates,
        "payload_candidates": payload_candidates,
        "host_payload_candidates": host_payload_candidates,
        "accepted_wrapper": accepted_wrapper,
        "accepted_payload": accepted_payload,
        "foreign_payloads": foreign_payloads,
        "ancestry": ancestry,
        "same_nonzero_process_group": same_process_group,
        "same_nonzero_session": same_session,
        "wrapper_started_no_later_than_payload": start_order,
    }


def audit_runtime_processes(processes: Iterable[Mapping[str, object]],
                            requirements: RuntimeRequirements,
                            path_policy: PathPolicy, *,
                            all_processes: Optional[
                                Iterable[Mapping[str, object]]] = None):
    snapshots = [dict(process) for process in processes]
    host_snapshots = ([dict(process) for process in all_processes]
                      if all_processes is not None else snapshots)
    gzserver_contract = _gzserver_contract(
        snapshots, host_snapshots, requirements)
    by_role = {role: [] for role in requirements.required_roles}
    for process in snapshots:
        role = classify_process(process, requirements)
        if role in by_role:
            by_role[role].append(process)
    missing = sorted(role for role, values in by_role.items() if not values)
    duplicates = sorted(role for role, values in by_role.items()
                        if len(values) > 1)
    role_records = {
        role: values[0] for role, values in by_role.items() if len(values) == 1
    }
    failure_reasons = [f"MISSING_ROLE:{role}" for role in missing]
    failure_reasons.extend(f"DUPLICATE_ROLE:{role}" for role in duplicates)
    failure_reasons.extend(gzserver_contract["failure_reasons"])
    gate = role_records.get("preflight_gate")
    if gate is not None and gate.get("state") not in ("T", "t"):
        failure_reasons.append("PREFLIGHT_GATE_NOT_STOPPED")
    master = role_records.get("roscore_master")
    parsed_master_uri = urllib.parse.urlparse(requirements.ros_master_uri)
    master_port = parsed_master_uri.port
    master_port_matches = False
    if master is not None and master_port is not None:
        command = [str(item) for item in master.get("command", ())]
        expected_port = str(master_port)
        master_port_matches = any(
            (item in ("-p", "--port") and index + 1 < len(command) and
             command[index + 1] == expected_port) or
            item == f"--port={expected_port}"
            for index, item in enumerate(command)
        )
        if not master_port_matches:
            failure_reasons.append("ROSCORE_MASTER_PORT_MISMATCH")

    expected_environment = {
        "ROS_MASTER_URI": requirements.ros_master_uri,
        "GAZEBO_MASTER_URI": requirements.gazebo_master_uri,
        "P450_HERMETIC_RUNTIME_ROOT": str(requirements.runtime_root),
        "P450_HERMETIC_REPO_ROOT": str(requirements.repo_root),
        "P450_PX4_ROOT": str(requirements.px4_executable.parents[3]),
    }
    environment_audits = {}
    for role, process in role_records.items():
        environment = process.get("environment", {}) or {}
        for key, expected in expected_environment.items():
            if environment.get(key) != expected:
                failure_reasons.append(f"{role}:ENV_MISMATCH:{key}")
        for key in ("HOME", "ROS_HOME", "ROS_LOG_DIR"):
            value = str(environment.get(key, ""))
            allowed_state_roots = ((requirements.runtime_root,) if key ==
                                   "HOME" else (
                                       requirements.runtime_root,
                                       requirements.trial_dir))
            if not any(
                    value == str(root) or value.startswith(str(root) + os.sep)
                    for root in allowed_state_roots):
                failure_reasons.append(f"{role}:RUNTIME_PATH_MISMATCH:{key}")
        path_audit = audit_environment_paths(
            environment, colon_path_keys=_COLON_PATH_KEYS,
            scalar_path_keys=_SCALAR_PATH_KEYS, policy=path_policy)
        environment_audits[role] = path_audit
        if not path_audit["complete"]:
            failure_reasons.append(f"{role}:ENVIRONMENT_PATH_POLICY")
        cwd_audit = path_policy.inspect(str(process.get("cwd", "")))
        if not cwd_audit["allowed"]:
            failure_reasons.append(f"{role}:CWD_PATH_POLICY")

    forbidden_hits = _historical_hits(snapshots, path_policy)
    if forbidden_hits:
        failure_reasons.append("FORBIDDEN_PATH_HIT")
    failure_reasons = sorted(set(failure_reasons))
    return {
        "schema_version": 1,
        "audit_wall_time": time.time(),
        "complete": not failure_reasons,
        "required_roles": list(requirements.required_roles),
        "missing_roles": missing,
        "duplicate_roles": duplicates,
        "failure_reasons": failure_reasons,
        "forbidden_hits": forbidden_hits,
        "roles": role_records,
        "gzserver_contract": gzserver_contract,
        "roscore_master_contract": {
            "implementation": "rosmaster_embedded_in_roscore_process",
            "master_uri": requirements.ros_master_uri,
            "master_port": master_port,
            "roscore_port_argument_matches": master_port_matches,
        },
        "environment_audits": environment_audits,
        "observed_process_count": len(snapshots),
    }


class AuditInterlock:
    """Write fail-closed evidence before releasing the stopped t0 authority."""

    def __init__(self, *, requirements: RuntimeRequirements,
                 path_policy: PathPolicy,
                 evidence_writer: Callable[[Mapping[str, object]], object],
                 signal_sender: Callable[[int, int], object] = os.kill):
        self.requirements = requirements
        self.path_policy = path_policy
        self.evidence_writer = evidence_writer
        self.signal_sender = signal_sender
        self.state = "WAITING_GATE"

    def audit_and_release(self, processes: Iterable[Mapping[str, object]]):
        if self.state != "WAITING_GATE":
            raise RuntimeError(f"interlock cannot run from {self.state}")
        self.state = "AUDITING"
        report = audit_runtime_processes(
            processes, self.requirements, self.path_policy)
        if not report["complete"]:
            self.state = "BLOCKED"
            payload = dict(report, interlock_state=self.state)
            self.evidence_writer(payload)
            return report
        gate = report["roles"]["preflight_gate"]
        self.state = "EVIDENCE_WRITTEN"
        payload = dict(report, interlock_state=self.state)
        try:
            self.evidence_writer(payload)
            self.signal_sender(int(gate["pid"]), signal.SIGCONT)
        except BaseException:
            self.state = "BLOCKED"
            raise
        self.state = "RELEASED"
        return report
