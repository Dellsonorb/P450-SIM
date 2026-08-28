"""Fail-closed, pre-t0 infrastructure bootstrap supervision.

This module deliberately has no operation that can release the Python startup
interlock.  It starts the exact frozen adapter, observes only the infrastructure
available while the gate is stopped, then destroys every owned process.
"""

from __future__ import annotations

import json
import os
import pathlib
import re
import secrets
import signal
import socket
import subprocess
import time
from dataclasses import dataclass, field
from typing import Mapping, Optional, Sequence

from .atomic import atomic_write_json
from .environment import RuntimeLayout, build_base_environment
from .launcher import prepare_runtime_state
from .paths import PathPolicy
from .process_audit import (
    RuntimeRequirements,
    audit_runtime_processes,
    collect_proc_snapshots,
    filter_trial_processes,
)
from .runtime_entry import build_environment_preflight


REQUIRED_SENSOR_TOPICS = (
    "/uav1/camera/color/image_raw",
    "/uav1/camera/depth/image_raw",
    "/uav1/camera/color/camera_info",
    "/uav1/camera/depth/camera_info",
    "/uav1/livox/lidar",
)
_REQUIRED_ROS_NODES = (
    "/gazebo",
    "/uav1/mavros",
    "/system_baseline_trial_orchestrator",
)
_FIXED_NETWORK_PORTS = (
    ("tcp", 4560),
    ("udp", 14540),
    ("udp", 14560),
    ("udp", 14580),
)
_LOADER_ERROR_PATTERNS = (
    re.compile(r"failed\s+to\s+load\s+(?:the\s+)?plugin", re.IGNORECASE),
    re.compile(r"cannot\s+open\s+shared\s+object\s+file", re.IGNORECASE),
    re.compile(r"error\s+while\s+loading\s+shared\s+libraries", re.IGNORECASE),
    re.compile(r"symbol\s+lookup\s+error", re.IGNORECASE),
    re.compile(r"undefined\s+symbol", re.IGNORECASE),
)
_DANGEROUS_MISSION_STATES = (
    "ARMING", "TAKEOFF", "MOVING", "SAMPLING", "NAVIGATING",
    "REFINING", "PLANNING", "PICKING", "VERIFYING_LIFT", "LIFT",
    "MISSION_STARTED", "ROBOT_EXECUTION", "T0_LATCHED",
)


def _resolved(path) -> pathlib.Path:
    return pathlib.Path(os.path.realpath(str(path)))


def _within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


@dataclass(frozen=True)
class BootstrapConfiguration:
    """Inputs for one hermetic, mission-gated infrastructure bootstrap."""

    paper_root: pathlib.Path
    runtime_root: pathlib.Path
    repo_root: pathlib.Path
    clean_devel: pathlib.Path
    px4_root: pathlib.Path
    evidence_path: pathlib.Path
    plugin_contract_path: pathlib.Path
    expected_candidate_sha: str
    scenario_id: str = "clear_nominal_side_up"
    expected_p450_model: str = "p450_D435i_mid360_0"
    startup_timeout: float = 180.0
    sample_timeout: float = 10.0
    teardown_timeout: float = 20.0
    required_sensor_topics: Sequence[str] = REQUIRED_SENSOR_TOPICS

    def __post_init__(self) -> None:
        for name in (
                "paper_root", "runtime_root", "repo_root", "clean_devel",
                "px4_root", "evidence_path", "plugin_contract_path"):
            object.__setattr__(self, name, _resolved(getattr(self, name)))
        paper_root = self.paper_root
        for name in (
                "runtime_root", "repo_root", "clean_devel", "px4_root",
                "evidence_path", "plugin_contract_path"):
            if not _within(getattr(self, name), paper_root):
                raise ValueError(f"{name} must remain below paper_root")
        if self.scenario_id != "clear_nominal_side_up":
            raise ValueError("only the canonical clear_nominal_side_up bootstrap is allowed")
        if not re.fullmatch(r"[0-9a-f]{7,40}", self.expected_candidate_sha):
            raise ValueError("expected_candidate_sha must be a Git object id")
        if any(float(value) <= 0.0 for value in (
                self.startup_timeout, self.sample_timeout,
                self.teardown_timeout)):
            raise ValueError("bootstrap timeouts must be positive")
        if self.runtime_root.exists() or self.runtime_root.is_symlink():
            raise FileExistsError(self.runtime_root)
        if self.evidence_path.exists() or self.evidence_path.is_symlink():
            raise FileExistsError(self.evidence_path)
        for name in ("paper_root", "repo_root", "clean_devel", "px4_root"):
            if not getattr(self, name).is_dir():
                raise FileNotFoundError(getattr(self, name))
        if not self.plugin_contract_path.is_file():
            raise FileNotFoundError(self.plugin_contract_path)
        adapter = self.adapter_path
        if not adapter.is_file() or not os.access(adapter, os.X_OK):
            raise ValueError(f"exact frozen adapter is not executable: {adapter}")

    @property
    def adapter_path(self) -> pathlib.Path:
        return _resolved(
            self.repo_root / "Modules/system_baseline_freeze/scripts/"
            "run_baseline_smoke.bash")


@dataclass
class BootstrapContext:
    runtime_root: pathlib.Path
    run_dir: pathlib.Path
    adapter_command: tuple
    owner_token: str
    sentinel_path: pathlib.Path
    release_token_path: pathlib.Path
    resume_ack_path: pathlib.Path
    runtime_audit_path: pathlib.Path
    environment_preflight_path: pathlib.Path
    environment: dict = field(default_factory=dict)
    ros_master_port: Optional[int] = None
    gazebo_master_port: Optional[int] = None
    required_plugins: tuple = ()


def _truth(value) -> bool:
    return value is True


def evaluate_bootstrap_observation(
        observation: Mapping[str, object], *,
        required_topics: Sequence[str] = REQUIRED_SENSOR_TOPICS,
        required_nodes: Sequence[str] = _REQUIRED_ROS_NODES,
        expected_p450_model: str = "p450_D435i_mid360_0"):
    """Evaluate a complete observation without trusting an overall PASS bit."""
    reasons = []
    process = observation.get("process_audit") or {}
    if not _truth(process.get("complete")):
        reasons.append("RUNTIME_PROCESS_AUDIT_INCOMPLETE")
    if not _truth((process.get("gzserver_contract") or {}).get("complete")):
        reasons.append("LOGICAL_GZSERVER_CONTRACT_INCOMPLETE")
    roles = process.get("roles") or {}
    for role in (
            "roscore_master", "gzserver", "px4", "mavros",
            "orchestrator", "preflight_gate"):
        if role not in roles:
            reasons.append(f"RUNTIME_ROLE_MISSING:{role}")
    if (roles.get("preflight_gate") or {}).get("state") not in ("T", "t"):
        reasons.append("PREFLIGHT_GATE_NOT_STOPPED")

    gate = observation.get("gate") or {}
    if not _truth(gate.get("sentinel_complete")):
        reasons.append("INTERLOCK_SENTINEL_INCOMPLETE")
    if gate.get("state") not in ("T", "t"):
        reasons.append("INTERLOCK_GATE_NOT_STOPPED")
    if _truth(gate.get("release_token_present")):
        reasons.append("INTERLOCK_RELEASE_TOKEN_PRESENT")
    if _truth(gate.get("resume_ack_present")):
        reasons.append("INTERLOCK_RESUME_ACK_PRESENT")

    nodes = set((observation.get("ros_graph") or {}).get("nodes") or ())
    for node in required_nodes:
        if node not in nodes:
            reasons.append(f"REQUIRED_ROS_NODE_MISSING:{node}")
    models = set((observation.get("models") or {}).get("names") or ())
    if expected_p450_model not in models:
        reasons.append("P450_MODEL_MISSING")

    topics = observation.get("topics") or {}
    for topic in required_topics:
        item = topics.get(topic) or {}
        if not (_truth(item.get("present")) and
                _truth(item.get("message_received"))):
            reasons.append(f"REQUIRED_SENSOR_TOPIC_UNAVAILABLE:{topic}")

    mavros = observation.get("mavros_state") or {}
    if not _truth(mavros.get("message_received")):
        reasons.append("MAVROS_STATE_UNAVAILABLE")
    if not _truth(mavros.get("connected")):
        reasons.append("MAVROS_NOT_CONNECTED")
    if _truth(mavros.get("armed")):
        reasons.append("P450_ARMED")
    viewpoint = observation.get("viewpoint_state") or {}
    if not _truth(viewpoint.get("message_received")):
        reasons.append("VIEWPOINT_STATE_UNAVAILABLE")
    if viewpoint.get("state") != "IDLE" or viewpoint.get("generation") != 0:
        reasons.append("VIEWPOINT_MISSION_NOT_IDLE")

    mission = observation.get("mission_boundary") or {}
    if _truth(mission.get("release_token_present")):
        reasons.append("INTERLOCK_RELEASE_TOKEN_PRESENT")
    if _truth(mission.get("resume_ack_present")):
        reasons.append("INTERLOCK_RESUME_ACK_PRESENT")
    if _truth(mission.get("result_present")) or _truth(
            mission.get("acceptance_present")):
        reasons.append("MISSION_TERMINAL_ARTIFACT_PRESENT")
    if _truth(mission.get("t0_latched")):
        reasons.append("T0_LATCHED")
    if (mission.get("dangerous_states") or
            mission.get("ground_activity_states")):
        reasons.append("MISSION_ACTIVITY_OBSERVED")

    plugins = observation.get("plugin_loading") or {}
    required_count = plugins.get("required_count")
    loaded_count = plugins.get("loaded_count")
    if (not isinstance(required_count, int) or required_count <= 0 or
            loaded_count != required_count or
            plugins.get("missing_required")):
        reasons.append("REQUIRED_PLUGIN_NOT_MAPPED")
    loader = observation.get("loader_log_audit") or {}
    if not isinstance(loader.get("scanned_file_count"), int) or \
            loader.get("scanned_file_count", 0) <= 0:
        reasons.append("RUNTIME_LOADER_LOG_NOT_AUDITED")
    if loader.get("error_count") != 0:
        reasons.append("SHARED_LIBRARY_LOADER_ERROR")
    history = observation.get("historical_path_audit") or {}
    if history.get("hit_count") != 0:
        reasons.append("HISTORICAL_PATH_HIT")

    reasons = sorted(set(reasons))
    return {
        "complete": not reasons,
        "failure_reasons": reasons,
        "check_count": (
            6 + len(required_nodes) + len(required_topics) + 12),
    }


def evaluate_post_sample_process_audit(initial_report, final_report):
    """Prove the mission gate and Gazebo identity survived sensor sampling."""
    initial = initial_report if isinstance(initial_report, Mapping) else {}
    final = final_report if isinstance(final_report, Mapping) else {}
    reasons = []
    if final.get("complete") is not True:
        reasons.append("POST_SAMPLE_PROCESS_AUDIT_INCOMPLETE")

    initial_gate = (initial.get("roles") or {}).get("preflight_gate") or {}
    final_gate = (final.get("roles") or {}).get("preflight_gate") or {}
    gate_identity = (
        initial_gate.get("pid"), initial_gate.get("start_time_ticks"))
    final_gate_identity = (
        final_gate.get("pid"), final_gate.get("start_time_ticks"))
    if (gate_identity != final_gate_identity or None in gate_identity or
            initial_gate.get("state") not in ("T", "t") or
            final_gate.get("state") not in ("T", "t")):
        reasons.append("PREFLIGHT_GATE_NOT_STABLY_STOPPED")

    identity_checks = {}
    for label, record_name in (
            ("GZSERVER_WRAPPER", "accepted_wrapper"),
            ("GZSERVER_PAYLOAD", "accepted_payload")):
        first = (initial.get("gzserver_contract") or {}).get(
            record_name) or {}
        second = (final.get("gzserver_contract") or {}).get(
            record_name) or {}
        first_identity = (first.get("pid"), first.get("start_time_ticks"))
        second_identity = (second.get("pid"), second.get("start_time_ticks"))
        stable = first_identity == second_identity and None not in first_identity
        identity_checks[label.lower()] = stable
        if not stable:
            reasons.append(f"{label}_IDENTITY_CHANGED")
    reasons = sorted(set(reasons))
    return {
        "complete": not reasons,
        "failure_reasons": reasons,
        "gate_identity": {
            "initial": list(gate_identity),
            "final": list(final_gate_identity),
        },
        "identity_checks": identity_checks,
    }


def _without_forbidden_policy_declaration(line: str, root: str) -> str:
    """Redact only the audit policy value, never another occurrence."""
    escaped = re.escape(root)
    patterns = (
        re.compile(
            r"(?P<prefix>['\"]?P450_HERMETIC_FORBIDDEN_ROOTS['\"]?"
            r"\s*:\s*['\"]?)" + escaped),
        re.compile(
            r"(?P<prefix>P450_HERMETIC_FORBIDDEN_ROOTS=)" + escaped),
    )
    value = line
    for pattern in patterns:
        value = pattern.sub(r"\g<prefix><AUDIT_POLICY_ROOT>", value)
    return value


def scan_runtime_logs(runtime_root: pathlib.Path, *, forbidden_roots=()):
    """Scan fresh runtime text logs for loader errors and historical paths."""
    root = pathlib.Path(runtime_root)
    forbidden = tuple(str(_resolved(path)) for path in forbidden_roots)
    loader_errors = []
    history_hits = []
    scanned = []
    candidates = sorted(
        path for path in root.rglob("*")
        if path.is_file() and not path.is_symlink() and
        (path.suffix.lower() in (".log", ".txt") or
         path.name in ("stdout", "stderr")))
    for path in candidates:
        try:
            raw = path.read_bytes()
        except OSError:
            continue
        truncated = len(raw) > 20 * 1024 * 1024
        text = raw[:20 * 1024 * 1024].decode("utf-8", errors="replace")
        scanned.append({
            "path": str(path), "bytes_examined": min(len(raw), 20 * 1024 * 1024),
            "truncated": truncated,
        })
        for number, line in enumerate(text.splitlines(), 1):
            patterns = [pattern.pattern for pattern in _LOADER_ERROR_PATTERNS
                        if pattern.search(line)]
            if patterns:
                loader_errors.append({
                    "path": str(path), "line": number,
                    "patterns": patterns, "text": line[:1000],
                })
            policy_redacted = line
            for item in forbidden:
                policy_redacted = _without_forbidden_policy_declaration(
                    policy_redacted, item)
            roots = [item for item in forbidden
                     if item and item in policy_redacted]
            if roots:
                history_hits.append({
                    "path": str(path), "line": number,
                    "forbidden_roots": roots, "text": line[:1000],
                })
    return {
        "loader_log_audit": {
            "scanned_file_count": len(scanned),
            "files": scanned,
            "error_count": len(loader_errors),
            "errors": loader_errors,
        },
        "historical_path_audit": {
            "hit_count": len(history_hits),
            "hits": history_hits,
        },
    }


def _read_required_plugins(contract_path: pathlib.Path, paper_root: pathlib.Path):
    payload = json.loads(pathlib.Path(contract_path).read_text(encoding="utf-8"))
    errors = []
    candidate = payload.get("candidate") or {}
    if payload.get("contract_complete") is not True:
        errors.append("PLUGIN_CONTRACT_INCOMPLETE")
    if payload.get("runtime_ready") is not True:
        errors.append("PLUGIN_CONTRACT_NOT_RUNTIME_READY")
    if payload.get("required_missing_count") != 0:
        errors.append("PLUGIN_CONTRACT_REQUIRED_MISSING")
    records = []
    for item in payload.get("libraries") or ():
        if item.get("runtime_class") != "REQUIRED":
            continue
        path = _resolved(item.get("resolved_path", ""))
        if not path.is_file():
            errors.append("PLUGIN_CONTRACT_PATH_MISSING:" + str(path))
        if not (_within(path, paper_root) or _within(path, pathlib.Path("/opt")) or
                _within(path, pathlib.Path("/usr")) or
                _within(path, pathlib.Path("/lib"))):
            errors.append("PLUGIN_CONTRACT_PATH_UNAPPROVED:" + str(path))
        records.append({
            "library": str(item.get("library", "")),
            "resolved_path": str(path),
            "runtime_class": "REQUIRED",
        })
    if not records:
        errors.append("PLUGIN_CONTRACT_HAS_NO_REQUIRED_LIBRARIES")
    return {
        "complete": not errors,
        "errors": sorted(set(errors)),
        "candidate": candidate,
        "records": tuple(records),
    }


def _allocate_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as stream:
        stream.bind(("127.0.0.1", 0))
        return int(stream.getsockname()[1])


def _port_open(port: int) -> bool:
    try:
        with socket.create_connection(("127.0.0.1", int(port)), timeout=0.2):
            return True
    except OSError:
        return False


def _port_available(protocol: str, port: int) -> bool:
    sock_type = socket.SOCK_STREAM if protocol == "tcp" else socket.SOCK_DGRAM
    with socket.socket(socket.AF_INET, sock_type) as stream:
        try:
            stream.bind(("0.0.0.0", int(port)))
        except OSError:
            return False
    return True


def _wait_for_tcp(port: int, timeout: float) -> None:
    deadline = time.monotonic() + float(timeout)
    while time.monotonic() < deadline:
        if _port_open(port):
            return
        time.sleep(0.05)
    raise TimeoutError(f"timed out waiting for TCP port {port}")


def _parse_environment(raw: bytes):
    values = {}
    for entry in raw.split(b"\0"):
        if b"=" not in entry:
            continue
        key, value = entry.split(b"=", 1)
        values[key.decode(errors="replace")] = value.decode(errors="replace")
    return values


def _first_yaml_document(text: str):
    try:
        import yaml
        for document in yaml.safe_load_all(text):
            if document is not None:
                return document
    except (ImportError, ValueError, TypeError):
        pass
    return None


def _string_message(text: str):
    payload = _first_yaml_document(text)
    if isinstance(payload, Mapping):
        value = payload.get("data")
        return value if isinstance(value, str) else None
    return None


class NativeBootstrapBackend:
    """Linux/ROS implementation; methods are split for fault-injection tests."""

    def _run(self, command, *, environment=None, cwd=None, timeout=10.0):
        return subprocess.run(
            tuple(str(item) for item in command), env=environment, cwd=cwd,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout,
            check=False)

    def prepare(self, configuration: BootstrapConfiguration,
                context: BootstrapContext):
        layout = RuntimeLayout(
            paper_root=configuration.paper_root,
            runtime_root=configuration.runtime_root,
            repo_root=configuration.repo_root,
            clean_devel=configuration.clean_devel,
            px4_root=configuration.px4_root)
        prepare_runtime_state(layout, python_version="3.8")
        context.ros_master_port = _allocate_port()
        context.gazebo_master_port = _allocate_port()
        if context.ros_master_port == context.gazebo_master_port:
            context.gazebo_master_port = _allocate_port()

        base = build_base_environment(os.environ, layout)
        base.update({
            "ROS_MASTER_URI": (
                f"http://127.0.0.1:{context.ros_master_port}"),
            "GAZEBO_MASTER_URI": (
                f"http://127.0.0.1:{context.gazebo_master_port}"),
            "PAPER_BENCHMARK_PROCESS_OWNER": context.owner_token,
        })
        source_command = (
            "/bin/bash", "--noprofile", "--norc", "-c",
            "set -e; set +u; source /opt/ros/noetic/setup.bash; "
            "source \"${P450_HERMETIC_CLEAN_DEVEL}/setup.bash\" --extend; "
            "set -u; exec /usr/bin/env -0",
        )
        expanded = self._run(
            source_command, environment=base, cwd=configuration.repo_root,
            timeout=20.0)
        if expanded.returncode != 0:
            raise RuntimeError(
                "clean ROS environment expansion failed: " +
                expanded.stderr.decode(errors="replace")[-2000:])
        environment = _parse_environment(expanded.stdout)
        context.environment = environment
        preflight = build_environment_preflight(
            environment, working_directory=configuration.repo_root)
        atomic_write_json(
            context.environment_preflight_path, preflight, overwrite=False)
        if not preflight.get("complete"):
            raise RuntimeError("hermetic environment preflight failed")

        head = self._run(
            ("/usr/bin/git", "-C", configuration.repo_root,
             "rev-parse", "HEAD"), timeout=5.0)
        status = self._run(
            ("/usr/bin/git", "-C", configuration.repo_root,
             "status", "--porcelain=v1", "--untracked-files=all"),
            timeout=10.0)
        actual_head = head.stdout.decode().strip()
        if head.returncode != 0 or actual_head != configuration.expected_candidate_sha:
            raise RuntimeError(
                f"candidate SHA mismatch: {actual_head!r}")
        if status.returncode != 0 or status.stdout.strip():
            raise RuntimeError("candidate repository is dirty")

        contract = _read_required_plugins(
            configuration.plugin_contract_path, configuration.paper_root)
        if not contract["complete"]:
            raise RuntimeError(
                "runtime plugin contract failed: " +
                ", ".join(contract["errors"]))
        if (contract["candidate"].get("head") !=
                configuration.expected_candidate_sha):
            raise RuntimeError("plugin contract candidate SHA mismatch")
        context.required_plugins = contract["records"]

        occupied = [f"{protocol}:{port}" for protocol, port in
                    _FIXED_NETWORK_PORTS if not _port_available(protocol, port)]
        if occupied:
            raise RuntimeError(
                "fixed PX4/MAVROS ports are occupied: " + ", ".join(occupied))
        return {
            "environment_preflight": preflight,
            "candidate": {"head": actual_head, "clean": True},
            "plugin_contract": {
                "complete": contract["complete"],
                "required_count": len(contract["records"]),
                "path": str(configuration.plugin_contract_path),
            },
            "ports": {
                "ros_master": context.ros_master_port,
                "gazebo_master": context.gazebo_master_port,
                "fixed": [
                    {"protocol": protocol, "port": port}
                    for protocol, port in _FIXED_NETWORK_PORTS],
            },
        }

    def start(self, configuration: BootstrapConfiguration,
              context: BootstrapContext):
        log_root = context.runtime_root / "bootstrap-supervisor"
        log_root.mkdir(parents=True, exist_ok=False)
        records = []
        roscore_log = (log_root / "roscore.log").open("wb")
        try:
            roscore = subprocess.Popen(
                ("/opt/ros/noetic/bin/roscore", "-p",
                 str(context.ros_master_port)),
                cwd=str(configuration.repo_root), env=context.environment,
                stdout=roscore_log, stderr=subprocess.STDOUT,
                start_new_session=True)
            records.append({
                "name": "roscore", "process": roscore,
                "log": roscore_log, "pid": roscore.pid,
            })
            _wait_for_tcp(context.ros_master_port, 20.0)
            adapter_log = (log_root / "adapter.log").open("wb")
            try:
                adapter = subprocess.Popen(
                    context.adapter_command,
                    cwd=str(configuration.repo_root), env=context.environment,
                    stdout=adapter_log, stderr=subprocess.STDOUT,
                    start_new_session=True)
            except BaseException:
                adapter_log.close()
                raise
            records.append({
                "name": "frozen_adapter", "process": adapter,
                "log": adapter_log, "pid": adapter.pid,
            })
            return {"records": records, "root_pids": [
                item["pid"] for item in records]}
        except BaseException:
            for item in records:
                try:
                    os.killpg(item["pid"], signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
                item["log"].close()
            raise

    def _ros_command(self, context, command, *, timeout):
        result = self._run(
            command, environment=context.environment,
            cwd=context.runtime_root, timeout=timeout)
        return {
            "command": [str(item) for item in command],
            "returncode": result.returncode,
            "stdout": result.stdout.decode("utf-8", errors="replace")[:20000],
            "stderr": result.stderr.decode("utf-8", errors="replace")[:4000],
        }

    def _sample_topic(self, context, topic, timeout, *, no_arrays=True):
        command = ["/opt/ros/noetic/bin/rostopic", "echo", "-n", "1"]
        if no_arrays:
            command.append("--noarr")
        command.append(topic)
        try:
            result = self._ros_command(context, command, timeout=timeout)
        except subprocess.TimeoutExpired:
            return {
                "present": True, "message_received": False,
                "returncode": 124, "stdout": "", "stderr": "timeout",
            }
        return {
            **result,
            "present": True,
            "message_received": result["returncode"] == 0 and
            bool(result["stdout"].strip()),
        }

    @staticmethod
    def _gate_audit(context, process_report):
        payload = None
        error = None
        try:
            payload = json.loads(
                context.sentinel_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError) as exc:
            error = f"{type(exc).__name__}: {exc}"
        gate = (process_report.get("roles") or {}).get("preflight_gate") or {}
        complete = bool(
            isinstance(payload, Mapping) and
            payload.get("state") == "ABOUT_TO_SIGSTOP" and
            payload.get("pid") == gate.get("pid") and
            payload.get("start_time_ticks") == gate.get("start_time_ticks") and
            _resolved(payload.get("target", "")) ==
            _resolved(context.environment.get("P450_INTERLOCK_TARGET", "")) and
            gate.get("state") in ("T", "t"))
        return {
            "sentinel_complete": complete,
            "state": gate.get("state"),
            "payload": payload,
            "error": error,
            "release_token_present": context.release_token_path.exists(),
            "resume_ack_present": context.resume_ack_path.exists(),
        }

    def _process_report(self, configuration, context):
        all_processes = collect_proc_snapshots()
        requirements = RuntimeRequirements(
            ros_master_uri=context.environment["ROS_MASTER_URI"],
            gazebo_master_uri=context.environment["GAZEBO_MASTER_URI"],
            runtime_root=context.runtime_root,
            trial_dir=context.run_dir,
            repo_root=configuration.repo_root,
            clean_devel=configuration.clean_devel,
            px4_executable=(
                configuration.px4_root /
                "build/amovlab_sitl_default/bin/px4"),
            stable_world=context.run_dir / "world-stable.sdf",
            gate_target=_resolved(
                context.environment["P450_INTERLOCK_TARGET"]),
        )
        selected = filter_trial_processes(all_processes, requirements)
        policy = PathPolicy(
            project_root=configuration.paper_root,
            system_roots=(pathlib.Path("/opt/ros/noetic"),
                          pathlib.Path("/usr"), pathlib.Path("/lib")),
            forbidden_roots=tuple(
                _resolved(item) for item in
                context.environment["P450_HERMETIC_FORBIDDEN_ROOTS"].split(
                    os.pathsep) if item))
        report = audit_runtime_processes(
            selected, requirements, policy, all_processes=all_processes)
        report["process_filter"] = {
            "all_process_count": len(all_processes),
            "selected_process_count": len(selected),
            "selection": (
                "exact ROS_MASTER_URI + GAZEBO_MASTER_URI + "
                "P450_HERMETIC_RUNTIME_ROOT"),
        }
        return report

    @staticmethod
    def _plugin_loading(process_report, required_plugins):
        payload = ((process_report.get("gzserver_contract") or {}).get(
            "accepted_payload") or {})
        mappings = {}
        for raw_path in payload.get("mapped_files") or ():
            path = _resolved(raw_path)
            mappings.setdefault(path.name, []).append(str(path))
        records = []
        missing = []
        for required in required_plugins:
            library = required["library"]
            loaded = sorted(set(mappings.get(library, ())))
            allowed = [path for path in loaded if (
                _within(pathlib.Path(path), pathlib.Path("/opt")) or
                _within(pathlib.Path(path), pathlib.Path("/usr")) or
                _within(pathlib.Path(path), pathlib.Path("/lib")) or
                _within(pathlib.Path(path), pathlib.Path("/media/lu/P450_PAPER/P450-PAPER")))]
            records.append({
                **required, "mapped_paths": loaded,
                "allowed_mapped_paths": allowed,
                "loaded": bool(allowed),
            })
            if not allowed:
                missing.append(library)
        return {
            "required_count": len(records),
            "loaded_count": sum(1 for item in records if item["loaded"]),
            "missing_required": missing,
            "records": records,
        }

    def observe(self, configuration: BootstrapConfiguration,
                context: BootstrapContext, handles):
        deadline = time.monotonic() + configuration.startup_timeout
        last_report = None
        last_nodes = []
        last_topics = []
        while time.monotonic() < deadline:
            exited = [item for item in handles["records"]
                      if item["process"].poll() is not None]
            if exited:
                raise RuntimeError(
                    "bootstrap root process exited early: " +
                    ", ".join(f"{item['name']}={item['process'].returncode}"
                              for item in exited))
            if context.sentinel_path.is_file() and (
                    context.run_dir / "world-stable.sdf").is_file():
                last_report = self._process_report(configuration, context)
                if last_report.get("complete"):
                    try:
                        node_result = self._ros_command(
                            context, ("/opt/ros/noetic/bin/rosnode", "list"),
                            timeout=3.0)
                        topic_result = self._ros_command(
                            context, ("/opt/ros/noetic/bin/rostopic", "list"),
                            timeout=3.0)
                    except subprocess.TimeoutExpired:
                        time.sleep(0.25)
                        continue
                    last_nodes = [line.strip() for line in
                                  node_result["stdout"].splitlines()
                                  if line.strip()]
                    last_topics = [line.strip() for line in
                                   topic_result["stdout"].splitlines()
                                   if line.strip()]
                    required_graph_topics = set(
                        configuration.required_sensor_topics) | {
                            "/gazebo/model_states", "/uav1/mavros/state",
                            "/m1/viewpoint_state",
                            "/m1/viewpoint_sequence_status",
                        }
                    if (set(_REQUIRED_ROS_NODES).issubset(last_nodes) and
                            required_graph_topics.issubset(last_topics)):
                        break
            time.sleep(0.25)
        else:
            reasons = ((last_report or {}).get("failure_reasons") or [])
            raise TimeoutError(
                "gate-held infrastructure readiness timed out: " +
                ", ".join(reasons))

        initial_report = last_report
        gate = self._gate_audit(context, initial_report)
        if not gate["sentinel_complete"]:
            raise RuntimeError("stopped interlock sentinel identity mismatch")

        topic_evidence = {}
        for topic in configuration.required_sensor_topics:
            topic_evidence[topic] = self._sample_topic(
                context, topic, configuration.sample_timeout)
        mavros_raw = self._sample_topic(
            context, "/uav1/mavros/state", configuration.sample_timeout)
        mavros_yaml = _first_yaml_document(mavros_raw.get("stdout", ""))
        mavros_state = {
            **mavros_raw,
            "connected": bool(isinstance(mavros_yaml, Mapping) and
                              mavros_yaml.get("connected") is True),
            "armed": bool(isinstance(mavros_yaml, Mapping) and
                          mavros_yaml.get("armed") is True),
            "parsed": mavros_yaml,
        }
        viewpoint_raw = self._sample_topic(
            context, "/m1/viewpoint_state", configuration.sample_timeout)
        sequence_raw = self._sample_topic(
            context, "/m1/viewpoint_sequence_status",
            configuration.sample_timeout)
        viewpoint_state = _string_message(viewpoint_raw.get("stdout", ""))
        sequence_text = _string_message(sequence_raw.get("stdout", ""))
        try:
            sequence = json.loads(sequence_text) if sequence_text else {}
        except (ValueError, TypeError):
            sequence = {}
        viewpoint = {
            **viewpoint_raw,
            "state": viewpoint_state,
            "generation": sequence.get("generation"),
            "sequence": sequence,
            "sequence_sample": sequence_raw,
        }
        model_raw = self._sample_topic(
            context, "/gazebo/model_states/name",
            configuration.sample_timeout, no_arrays=False)
        parsed_names = _first_yaml_document(model_raw.get("stdout", ""))
        names = parsed_names if isinstance(parsed_names, list) else []

        # Graph membership may be caused by subscribers before the model's
        # Gazebo plugins have finished loading.  Take the authoritative maps
        # snapshot only after real sensor messages and model state arrived.
        final_report = self._process_report(configuration, context)
        process_stability = evaluate_post_sample_process_audit(
            initial_report, final_report)
        if not process_stability["complete"]:
            raise RuntimeError(
                "post-sample runtime identity changed: " +
                ", ".join(process_stability["failure_reasons"]))
        gate = self._gate_audit(context, final_report)
        if not gate["sentinel_complete"]:
            raise RuntimeError(
                "post-sample stopped interlock identity mismatch")
        final_report["audit_phase"] = "POST_SENSOR_SAMPLE_GATE_HELD"
        final_report["pre_to_post_sample_stability"] = process_stability
        atomic_write_json(
            context.runtime_audit_path, final_report, overwrite=False)

        optional = {}
        for topic in ("/baseline/brick_stability/status",
                      "/ground_pick/status",
                      "/m2/shared_world_preflight/status"):
            if topic in last_topics:
                optional[topic] = self._sample_topic(
                    context, topic, min(1.0, configuration.sample_timeout))
        dangerous_states = []
        ground_states = []
        t0_latched = False
        for topic, sample in optional.items():
            value = _string_message(sample.get("stdout", ""))
            parsed = None
            if value:
                try:
                    parsed = json.loads(value)
                except (ValueError, TypeError):
                    parsed = value
            serialized = json.dumps(parsed, sort_keys=True) if not isinstance(
                parsed, str) else parsed
            matches = [state for state in _DANGEROUS_MISSION_STATES
                       if state in serialized.upper()]
            dangerous_states.extend(f"{topic}:{state}" for state in matches)
            if topic == "/ground_pick/status" and parsed:
                ground_states.append(parsed)
            if (topic == "/baseline/brick_stability/status" and
                    isinstance(parsed, Mapping) and
                    (parsed.get("reason") == "T0_LATCHED" or
                     parsed.get("state") == "ROBOT_EXECUTION")):
                t0_latched = True

        plugin_loading = self._plugin_loading(
            final_report, context.required_plugins)
        log_audit = scan_runtime_logs(
            context.runtime_root,
            forbidden_roots=tuple(
                pathlib.Path(item) for item in
                context.environment["P450_HERMETIC_FORBIDDEN_ROOTS"].split(
                    os.pathsep) if item))
        mission_boundary = {
            "release_token_present": context.release_token_path.exists(),
            "resume_ack_present": context.resume_ack_path.exists(),
            "result_present": (context.run_dir / "result.json").exists(),
            "acceptance_present": (
                context.run_dir / "acceptance.json").exists(),
            "t0_latched": t0_latched,
            "dangerous_states": sorted(set(dangerous_states)),
            "ground_activity_states": ground_states,
            "optional_status_samples": optional,
        }
        return {
            "process_audit": final_report,
            "post_sample_process_stability": process_stability,
            "gate": gate,
            "ros_graph": {"nodes": last_nodes, "topics": last_topics},
            "models": {**model_raw, "names": names},
            "topics": topic_evidence,
            "mavros_state": mavros_state,
            "viewpoint_state": viewpoint,
            "mission_boundary": mission_boundary,
            "plugin_loading": plugin_loading,
            **log_audit,
        }

    @staticmethod
    def _owned_processes(owner_token):
        return [process for process in collect_proc_snapshots()
                if (process.get("environment") or {}).get(
                    "PAPER_BENCHMARK_PROCESS_OWNER") == owner_token and
                process.get("state") != "Z"]

    def teardown(self, configuration: BootstrapConfiguration,
                 context: BootstrapContext, handles):
        records = list((handles or {}).get("records") or ())
        signals = []
        for item in reversed(records):
            try:
                os.killpg(int(item["pid"]), signal.SIGINT)
                signals.append({"pid": item["pid"], "signal": "SIGINT"})
            except (ProcessLookupError, PermissionError):
                pass
        deadline = time.monotonic() + min(
            5.0, configuration.teardown_timeout * 0.5)
        remaining = self._owned_processes(context.owner_token)
        while remaining and time.monotonic() < deadline:
            time.sleep(0.10)
            remaining = self._owned_processes(context.owner_token)
        for process in remaining:
            try:
                os.kill(int(process["pid"]), signal.SIGKILL)
                signals.append({"pid": process["pid"], "signal": "SIGKILL"})
            except (ProcessLookupError, PermissionError):
                pass
        final_deadline = time.monotonic() + max(
            0.5, configuration.teardown_timeout * 0.5)
        while time.monotonic() < final_deadline:
            remaining = self._owned_processes(context.owner_token)
            if not remaining:
                break
            time.sleep(0.05)
        for item in records:
            try:
                item["process"].wait(timeout=0.2)
            except (subprocess.TimeoutExpired, ProcessLookupError):
                pass
            try:
                item["log"].close()
            except (OSError, AttributeError):
                pass
        remaining = self._owned_processes(context.owner_token)
        private_clear = all(
            not _port_open(port) for port in
            (context.ros_master_port, context.gazebo_master_port)
            if port is not None)
        fixed = [{
            "protocol": protocol, "port": port,
            "available": _port_available(protocol, port),
        } for protocol, port in _FIXED_NETWORK_PORTS]
        fixed_clear = all(item["available"] for item in fixed)
        return {
            "complete": not remaining and private_clear and fixed_clear,
            "signals": signals,
            "owned_process_count_after": len(remaining),
            "owned_processes_after": remaining,
            "owned_ports_clear": private_clear,
            "fixed_network_ports_clear": fixed_clear,
            "fixed_network_ports": fixed,
        }


class GateHeldBootstrap:
    """Supervisor that can observe infrastructure but cannot release t0."""

    def __init__(self, configuration: BootstrapConfiguration, backend=None):
        self.configuration = configuration
        self.backend = backend if backend is not None else NativeBootstrapBackend()

    def _context(self):
        runtime = self.configuration.runtime_root
        run_dir = runtime / "bootstrap-run"
        audit = runtime / "audit"
        command = (
            str(self.configuration.adapter_path),
            "--scenario-id", self.configuration.scenario_id,
            "--run-dir", str(run_dir),
            "--gui=false",
        )
        return BootstrapContext(
            runtime_root=runtime,
            run_dir=run_dir,
            adapter_command=command,
            owner_token="infrastructure-bootstrap-" + secrets.token_hex(32),
            sentinel_path=audit / "interlock-stopped.json",
            release_token_path=audit / "interlock-release.json",
            resume_ack_path=audit / "interlock-resume.json",
            runtime_audit_path=audit / "runtime-environment.json",
            environment_preflight_path=audit / "environment-preflight.json",
        )

    def run(self):
        configuration = self.configuration
        context = self._context()
        started = time.time()
        preparation = {}
        observation = {}
        evaluation = {
            "complete": False,
            "failure_reasons": ["BOOTSTRAP_NOT_OBSERVED"],
        }
        handles = {}
        errors = []
        teardown = {
            "complete": False,
            "reason": "TEARDOWN_NOT_RUN",
        }
        prepared = False
        try:
            preparation = self.backend.prepare(configuration, context)
            prepared = True
            handles = self.backend.start(configuration, context)
            observation = self.backend.observe(configuration, context, handles)
            # Paths are checked by the supervisor itself rather than trusted
            # from a backend observation.
            gate = dict(observation.get("gate") or {})
            gate.update({
                "release_token_present": context.release_token_path.exists(),
                "resume_ack_present": context.resume_ack_path.exists(),
            })
            observation["gate"] = gate
            mission = dict(observation.get("mission_boundary") or {})
            mission.update({
                "release_token_present": context.release_token_path.exists(),
                "resume_ack_present": context.resume_ack_path.exists(),
            })
            observation["mission_boundary"] = mission
            evaluation = evaluate_bootstrap_observation(
                observation,
                required_topics=configuration.required_sensor_topics,
                expected_p450_model=configuration.expected_p450_model)
        except BaseException as exc:
            errors.append({
                "stage": "OBSERVE" if handles else (
                    "START" if prepared else "PREPARE"),
                "type": type(exc).__name__, "message": str(exc),
            })
            evaluation = {
                "complete": False,
                "failure_reasons": ["BOOTSTRAP_OBSERVATION_ERROR"],
            }
        finally:
            if prepared:
                try:
                    teardown = self.backend.teardown(
                        configuration, context, handles)
                except BaseException as exc:
                    errors.append({
                        "stage": "TEARDOWN", "type": type(exc).__name__,
                        "message": str(exc),
                    })
                    teardown = {
                        "complete": False,
                        "error": f"{type(exc).__name__}: {exc}",
                    }

        final_reasons = list(evaluation.get("failure_reasons") or ())
        if not teardown.get("complete"):
            final_reasons.append("OWNED_TEARDOWN_INCOMPLETE")
        if context.release_token_path.exists():
            final_reasons.append("INTERLOCK_RELEASE_TOKEN_PRESENT")
        if context.resume_ack_path.exists():
            final_reasons.append("INTERLOCK_RESUME_ACK_PRESENT")
        final_reasons = sorted(set(final_reasons))
        report = {
            "schema_version": 1,
            "kind": "GATE_HELD_INFRASTRUCTURE_BOOTSTRAP",
            "status": (
                "PASS" if not final_reasons else "BLOCKER"),
            "complete": not final_reasons,
            "failure_reasons": final_reasons,
            "started_wall_time": started,
            "ended_wall_time": time.time(),
            "configuration": {
                "paper_root": str(configuration.paper_root),
                "runtime_root": str(configuration.runtime_root),
                "repo_root": str(configuration.repo_root),
                "clean_devel": str(configuration.clean_devel),
                "px4_root": str(configuration.px4_root),
                "plugin_contract_path": str(configuration.plugin_contract_path),
                "evidence_path": str(configuration.evidence_path),
                "expected_candidate_sha": configuration.expected_candidate_sha,
                "scenario_id": configuration.scenario_id,
                "expected_p450_model": configuration.expected_p450_model,
                "required_sensor_topics": list(
                    configuration.required_sensor_topics),
                "adapter_command": list(context.adapter_command),
                "mission_gate_policy": "NEVER_RELEASE",
            },
            "preparation": preparation,
            "observation": observation,
            "evaluation": evaluation,
            "teardown": teardown,
            "errors": errors,
            "interlock_final": {
                "sentinel_present": context.sentinel_path.is_file(),
                "release_token_present": context.release_token_path.exists(),
                "resume_ack_present": context.resume_ack_path.exists(),
            },
        }
        atomic_write_json(configuration.evidence_path, report, overwrite=False)
        return report


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(
        description="Run one mission-gated infrastructure bootstrap")
    parser.add_argument("--paper-root", required=True, type=pathlib.Path)
    parser.add_argument("--runtime-root", required=True, type=pathlib.Path)
    parser.add_argument("--repo-root", required=True, type=pathlib.Path)
    parser.add_argument("--clean-devel", required=True, type=pathlib.Path)
    parser.add_argument("--px4-root", required=True, type=pathlib.Path)
    parser.add_argument("--plugin-contract", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--candidate-sha", required=True)
    parser.add_argument("--startup-timeout", type=float, default=180.0)
    parser.add_argument("--sample-timeout", type=float, default=10.0)
    parser.add_argument("--teardown-timeout", type=float, default=20.0)
    arguments = parser.parse_args(argv)
    try:
        configuration = BootstrapConfiguration(
            paper_root=arguments.paper_root,
            runtime_root=arguments.runtime_root,
            repo_root=arguments.repo_root,
            clean_devel=arguments.clean_devel,
            px4_root=arguments.px4_root,
            evidence_path=arguments.output,
            plugin_contract_path=arguments.plugin_contract,
            expected_candidate_sha=arguments.candidate_sha,
            startup_timeout=arguments.startup_timeout,
            sample_timeout=arguments.sample_timeout,
            teardown_timeout=arguments.teardown_timeout,
        )
        report = GateHeldBootstrap(configuration).run()
    except BaseException as exc:
        print(f"bootstrap setup failed: {type(exc).__name__}: {exc}",
              file=os.sys.stderr)
        return 2
    print(json.dumps({
        "complete": report["complete"],
        "status": report["status"],
        "failure_reasons": report["failure_reasons"],
        "evidence": str(configuration.evidence_path),
    }, indent=2, sort_keys=True))
    return 0 if report["complete"] else 2
