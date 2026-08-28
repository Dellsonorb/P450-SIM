"""In-memory hooks around the immutable paper benchmark runner."""

from __future__ import annotations

import json
import hashlib
import os
import pathlib
import secrets
import signal
import stat
import time
from dataclasses import dataclass, field
from typing import Callable, Mapping, Optional

from .atomic import atomic_write_json
from .process_audit import (
    PROCESS_ENVIRONMENT_KEYS,
    RuntimeRequirements,
    audit_runtime_processes,
    collect_proc_snapshots,
    filter_trial_processes,
)


@dataclass(frozen=True)
class HookConfiguration:
    preflight_path: pathlib.Path
    adapter_name: str
    checkpoint_factory: Callable[[pathlib.Path, object], object]
    canonical_repo_root: Optional[pathlib.Path] = None
    expected_adapter_path: Optional[pathlib.Path] = None
    additional_json_evidence: Mapping[str, pathlib.Path] = field(
        default_factory=dict)


class RuntimeCheckpoint:
    """Two-phase audit: first keep STOP, then authorize at task-wait entry."""

    def __init__(self, *, requirements: RuntimeRequirements, path_policy,
                 sentinel_path: pathlib.Path,
                 runtime_evidence_path: pathlib.Path,
                 trial_evidence_path: pathlib.Path,
                 release_token_path: pathlib.Path,
                 trial_release_token_path: pathlib.Path,
                 resume_ack_path: pathlib.Path,
                 trial_resume_ack_path: pathlib.Path,
                 proc_collector: Callable[[], object] = collect_proc_snapshots,
                 signal_sender: Callable[[int, int], object] = os.kill,
                 resume_timeout: float = 5.0):
        self.requirements = requirements
        self.path_policy = path_policy
        self.sentinel_path = pathlib.Path(sentinel_path)
        self.runtime_evidence_path = pathlib.Path(runtime_evidence_path)
        self.trial_evidence_path = pathlib.Path(trial_evidence_path)
        self.release_token_path = pathlib.Path(release_token_path)
        self.trial_release_token_path = pathlib.Path(trial_release_token_path)
        self.resume_ack_path = pathlib.Path(resume_ack_path)
        self.trial_resume_ack_path = pathlib.Path(trial_resume_ack_path)
        self.proc_collector = proc_collector
        self.signal_sender = signal_sender
        self.resume_timeout = float(resume_timeout)
        self.state = "WAITING_FIRST_AUDIT"
        self._first_report = None

    def _sentinel_audit(self, report: Mapping[str, object]):
        checks = {
            "present": self.sentinel_path.is_file(),
            "state": False,
            "pid": False,
            "start_time_ticks": False,
            "target": False,
        }
        payload = None
        error = None
        try:
            payload = json.loads(self.sentinel_path.read_text(encoding="utf-8"))
            gate = report.get("roles", {}).get("preflight_gate", {})
            checks.update({
                "state": payload.get("state") == "ABOUT_TO_SIGSTOP",
                "pid": payload.get("pid") == gate.get("pid"),
                "start_time_ticks": (
                    payload.get("start_time_ticks") ==
                    gate.get("start_time_ticks")),
                "target": (
                    os.path.realpath(str(payload.get("target", ""))) ==
                    str(self.requirements.gate_target)),
            })
        except (OSError, ValueError, TypeError) as exc:
            error = f"{type(exc).__name__}: {exc}"
        return {
            "complete": all(checks.values()),
            "checks": checks,
            "payload": payload,
            "error": error,
        }

    @staticmethod
    def _digest(path):
        return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()

    def _write_pair(self, runtime_path, trial_path, payload):
        atomic_write_json(
            runtime_path, payload, overwrite=False)
        atomic_write_json(
            trial_path, payload, overwrite=False)

    def _collect_audit(self):
        all_processes = list(self.proc_collector())
        processes = filter_trial_processes(all_processes, self.requirements)
        report = audit_runtime_processes(
            processes, self.requirements, self.path_policy,
            all_processes=all_processes)
        report["process_filter"] = {
            "all_process_count": len(all_processes),
            "selected_process_count": len(processes),
            "selection": (
                "exact ROS_MASTER_URI + GAZEBO_MASTER_URI + "
                "P450_HERMETIC_RUNTIME_ROOT"),
        }
        sentinel = self._sentinel_audit(report)
        reasons = list(report["failure_reasons"])
        if not sentinel["complete"]:
            reasons.append("INTERLOCK_SENTINEL_IDENTITY_MISMATCH")
        report.update({
            "complete": not reasons,
            "failure_reasons": sorted(set(reasons)),
            "interlock_sentinel": sentinel,
        })
        return report

    @staticmethod
    def _gate_identity(report, target):
        gate = (report.get("roles") or {}).get("preflight_gate") or {}
        return {
            "pid": gate.get("pid"),
            "start_time_ticks": gate.get("start_time_ticks"),
            "state": gate.get("state"),
            "target": str(target),
        }

    def first_audit(self):
        if self.state != "WAITING_FIRST_AUDIT":
            raise RuntimeError(f"first audit cannot run from {self.state}")
        report = self._collect_audit()
        report["audit_phase"] = "FIRST_AUDIT_GATE_HELD"
        report["first_audit_completed_wall_time"] = time.time()
        if not report["complete"]:
            report["interlock_state"] = "BLOCKED"
            self._write_pair(
                self.runtime_evidence_path, self.trial_evidence_path, report)
            self.state = "BLOCKED"
            raise RuntimeError(
                "runtime first audit blocked: " +
                ", ".join(report["failure_reasons"]))
        self._first_report = report
        self.state = "FIRST_AUDITED_GATE_HELD"
        return report

    def _identity_chain(self, second_report):
        sentinel = self._first_report["interlock_sentinel"]["payload"]
        identities = [
            {
                "source": "sentinel",
                "pid": sentinel.get("pid"),
                "start_time_ticks": sentinel.get("start_time_ticks"),
                "state": "T",
                "target": os.path.realpath(str(sentinel.get("target", ""))),
            },
            {"source": "first_audit", **self._gate_identity(
                self._first_report, self.requirements.gate_target)},
            {"source": "second_audit", **self._gate_identity(
                second_report, self.requirements.gate_target)},
        ]
        identity_keys = {(item["pid"], item["start_time_ticks"],
                          item["target"]) for item in identities}
        stopped = all(item["state"] in ("T", "t") for item in identities)
        return {
            "complete": len(identity_keys) == 1 and stopped,
            "count": len(identities),
            "all_stopped": stopped,
            "identities": identities,
        }

    def _critical_identity_stability(self, second_report):
        checks = {}
        for role in self.requirements.required_roles:
            first = self._first_report["roles"].get(role, {})
            second = second_report["roles"].get(role, {})
            checks[role] = (
                first.get("pid") == second.get("pid") and
                first.get("start_time_ticks") ==
                second.get("start_time_ticks"))
        first_contract = self._first_report.get("gzserver_contract", {})
        second_contract = second_report.get("gzserver_contract", {})
        for name, record_name in (
                ("gzserver_wrapper", "accepted_wrapper"),
                ("gzserver_payload", "accepted_payload")):
            first = first_contract.get(record_name) or {}
            second = second_contract.get(record_name) or {}
            checks[name] = (
                first.get("pid") is not None and
                first.get("pid") == second.get("pid") and
                first.get("start_time_ticks") ==
                second.get("start_time_ticks"))
        return {"complete": all(checks.values()), "checks": checks}

    def _resume_audit(self, runtime_audit_sha, release_token_sha):
        deadline = time.monotonic() + self.resume_timeout
        while time.monotonic() < deadline:
            if self.resume_ack_path.is_file() and self.resume_ack_path.stat().st_size:
                break
            time.sleep(0.01)
        try:
            payload = json.loads(
                self.resume_ack_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError) as exc:
            return {"complete": False, "error": f"{type(exc).__name__}: {exc}"}
        gate = self._gate_identity(
            self._first_report, self.requirements.gate_target)
        checks = {
            "state": payload.get("state") == "RESUME_VALIDATED",
            "pid": payload.get("pid") == gate["pid"],
            "start_time_ticks": (
                payload.get("start_time_ticks") == gate["start_time_ticks"]),
            "target": os.path.realpath(str(payload.get("target", ""))) == str(
                self.requirements.gate_target),
            "challenge_nonce": (
                payload.get("challenge_nonce") ==
                self._first_report["interlock_sentinel"]["payload"].get(
                    "challenge_nonce")),
            "runtime_audit_sha256": (
                payload.get("runtime_audit_sha256") == runtime_audit_sha),
            "release_token_sha256": (
                payload.get("release_token_sha256") == release_token_sha),
            "resume_checks": (
                isinstance(payload.get("checks"), Mapping) and
                all(payload["checks"].values())),
        }
        return {
            "complete": all(checks.values()), "checks": checks,
            "payload": payload,
        }

    def release(self):
        if self.state != "FIRST_AUDITED_GATE_HELD":
            raise RuntimeError(f"release cannot run from {self.state}")
        second = self._collect_audit()
        chain = self._identity_chain(second)
        stability = self._critical_identity_stability(second)
        reasons = list(second["failure_reasons"])
        if not chain["complete"]:
            reasons.append("GATE_IDENTITY_CHAIN_MISMATCH")
        if not stability["complete"]:
            reasons.append("CRITICAL_PROCESS_IDENTITY_CHANGED")
        reasons = sorted(set(reasons))
        gate_identity = self._gate_identity(
            second, self.requirements.gate_target)
        report = {
            "schema_version": 1,
            "complete": not reasons,
            "audit_phase": "SECOND_AUDIT_BEFORE_TASK_WAIT",
            "audit_completed_wall_time": time.time(),
            "failure_reasons": reasons,
            "first_audit": self._first_report,
            "second_audit": second,
            "gate_identity": gate_identity,
            "gate_identity_chain": chain,
            "critical_identity_stability": stability,
            "interlock_state": (
                "RELEASE_AUTHORIZED_PENDING" if not reasons else "BLOCKED"),
            "immutable_pre_release_evidence": True,
        }
        self._write_pair(
            self.runtime_evidence_path, self.trial_evidence_path, report)
        if reasons:
            self.state = "BLOCKED"
            raise RuntimeError(
                "runtime audit blocked: " + ", ".join(reasons))

        sentinel = self._first_report["interlock_sentinel"]["payload"]
        runtime_audit_sha = self._digest(self.runtime_evidence_path)
        token = {
            "schema_version": 1,
            "state": "RELEASE_AUTHORIZED",
            "authorized_wall_time": time.time(),
            "pid": gate_identity["pid"],
            "start_time_ticks": gate_identity["start_time_ticks"],
            "target": gate_identity["target"],
            "challenge_nonce": sentinel.get("challenge_nonce"),
            "sentinel_sha256": self._digest(self.sentinel_path),
            "runtime_audit_sha256": runtime_audit_sha,
            "token_nonce": secrets.token_hex(32),
        }
        self._write_pair(
            self.release_token_path, self.trial_release_token_path, token)
        token_sha = self._digest(self.release_token_path)
        self.signal_sender(int(gate_identity["pid"]), signal.SIGCONT)
        resume = self._resume_audit(runtime_audit_sha, token_sha)
        if self.resume_ack_path.is_file():
            atomic_write_json(
                self.trial_resume_ack_path,
                json.loads(self.resume_ack_path.read_text(encoding="utf-8")),
                overwrite=False)
        if not resume["complete"]:
            self.state = "BLOCKED"
            raise RuntimeError("gate resume acknowledgement blocked")
        self.state = "RELEASED_RESUME_VALIDATED"
        return {**report, "resume_acknowledgement": resume}


def _read_complete_preflight(path: pathlib.Path):
    try:
        payload = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        raise RuntimeError(f"environment preflight is invalid: {exc}") from exc
    if not isinstance(payload, Mapping) or payload.get("complete") is not True:
        raise RuntimeError("environment preflight is incomplete")
    return dict(payload)


def _strict_resolved_path(raw_path, *, label):
    path = pathlib.Path(str(raw_path))
    if not path.is_absolute():
        raise RuntimeError(f"adapter command {label} is not absolute: {path}")
    try:
        resolved = path.resolve(strict=True)
    except (OSError, RuntimeError) as exc:
        raise RuntimeError(
            f"adapter command {label} does not resolve strictly: {exc}") from exc
    if path != resolved:
        raise RuntimeError(
            f"adapter command {label} is not its strict realpath: {path}")
    return resolved


def _path_is_under(path: pathlib.Path, root: pathlib.Path) -> bool:
    return path == root or str(path).startswith(str(root) + os.sep)


def _validate_adapter_command(record, configuration: HookConfiguration):
    if (configuration.canonical_repo_root is None or
            configuration.expected_adapter_path is None):
        raise RuntimeError("adapter command contract is incomplete")
    try:
        command = tuple(record.command)
    except (AttributeError, TypeError) as exc:
        raise RuntimeError("adapter command is unavailable") from exc
    if not command:
        raise RuntimeError("adapter command is empty")

    root = _strict_resolved_path(
        configuration.canonical_repo_root, label="canonical repo root")
    expected = _strict_resolved_path(
        configuration.expected_adapter_path, label="expected wrapper")
    actual = _strict_resolved_path(command[0], label="executable")
    try:
        mode = actual.stat().st_mode
    except OSError as exc:
        raise RuntimeError(
            f"adapter command executable cannot be stated: {exc}") from exc
    if not stat.S_ISREG(mode) or not os.access(str(actual), os.X_OK):
        raise RuntimeError(
            f"adapter command executable is not a regular executable: {actual}")
    if not _path_is_under(expected, root):
        raise RuntimeError(
            f"adapter command expected wrapper escaped canonical repo: {expected}")
    if actual != expected:
        raise RuntimeError(
            f"adapter command executable is not exact expected wrapper: "
            f"{actual} != {expected}")
    if not _path_is_under(actual, root):
        raise RuntimeError(
            f"adapter command executable escaped canonical repo: {actual}")
    return actual


def install_runner_hooks(runner_module, lifecycle_module,
                         configuration: HookConfiguration):
    """Patch module objects in memory; no candidate file is changed."""
    if getattr(lifecycle_module, "_P450_HERMETIC_HOOK_INSTALLED", False):
        raise RuntimeError("hermetic runner hooks already installed")
    preflight = _read_complete_preflight(configuration.preflight_path)
    additional_evidence = {}
    for name, source in configuration.additional_json_evidence.items():
        if pathlib.PurePath(name).name != name:
            raise RuntimeError(f"unsafe evidence filename: {name}")
        try:
            payload = json.loads(pathlib.Path(source).read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError) as exc:
            raise RuntimeError(f"additional evidence is invalid: {name}: {exc}")
        if not isinstance(payload, Mapping):
            raise RuntimeError(f"additional evidence is not a mapping: {name}")
        additional_evidence[name] = dict(payload)
    original_prepare = runner_module.prepare_trial_directory
    original_snapshot = lifecycle_module.ProcessRecord.process_group_snapshot
    original_wait = runner_module._wait_for_terminal
    state = {
        "trial_dir": None, "first_audit_complete": False,
        "release_complete": False, "checkpoint": None,
    }

    def prepare_with_evidence(path):
        trial_dir = pathlib.Path(original_prepare(path))
        atomic_write_json(
            trial_dir / "environment-preflight.json", preflight,
            overwrite=False)
        for name, payload in additional_evidence.items():
            atomic_write_json(trial_dir / name, payload, overwrite=False)
        state["trial_dir"] = trial_dir
        return trial_dir

    def snapshot_with_checkpoint(record):
        snapshot = original_snapshot(record)
        if (record.name == configuration.adapter_name and
                not state["first_audit_complete"]):
            if state["trial_dir"] is None:
                raise RuntimeError("runtime checkpoint preceded trial preparation")
            _validate_adapter_command(record, configuration)
            checkpoint = configuration.checkpoint_factory(
                state["trial_dir"], snapshot)
            report = checkpoint.first_audit()
            if report.get("complete") is not True:
                raise RuntimeError("runtime first audit returned incomplete")
            state["checkpoint"] = checkpoint
            state["first_audit_complete"] = True
        return snapshot

    def wait_with_release(*args, **kwargs):
        if not state["first_audit_complete"] or state["checkpoint"] is None:
            raise RuntimeError("task wait reached before hermetic first audit")
        if not state["release_complete"]:
            report = state["checkpoint"].release()
            if report.get("complete") is not True:
                raise RuntimeError("runtime release audit returned incomplete")
            state["release_complete"] = True
        return original_wait(*args, **kwargs)

    runner_module.prepare_trial_directory = prepare_with_evidence
    lifecycle_module.ProcessRecord.process_group_snapshot = (
        snapshot_with_checkpoint)
    runner_module._wait_for_terminal = wait_with_release
    keys = tuple(lifecycle_module._PROCESS_ENVIRONMENT_KEYS)
    lifecycle_module._PROCESS_ENVIRONMENT_KEYS = tuple(dict.fromkeys(
        keys + tuple(PROCESS_ENVIRONMENT_KEYS)))
    lifecycle_module._P450_HERMETIC_HOOK_INSTALLED = True
    return state
