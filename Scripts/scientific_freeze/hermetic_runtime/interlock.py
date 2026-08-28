"""Python-startup interlock for the exact PRE_TRIAL/t0 gate process."""

from __future__ import annotations

import os
import pathlib
import hashlib
import json
import secrets
import signal
import sys
import time
from typing import Callable, Mapping, Optional, Sequence

from .atomic import atomic_write_json
from .process_audit import read_proc_snapshot


class ResumeValidationError(RuntimeError):
    """The stopped gate resumed without a valid auditor authorization."""


def _within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _exact_target(argv: Sequence[str], configured: str) -> bool:
    if not argv or not configured:
        return False
    return os.path.realpath(str(argv[0])) == os.path.realpath(configured)


def arm_interlock(*, argv: Sequence[str], environment: Mapping[str, str],
                  pid: Optional[int] = None,
                  identity_reader: Callable[[int], Mapping[str, object]] =
                  read_proc_snapshot,
                  signal_sender: Callable[[int, int], object] = os.kill):
    """Atomically identify this exact script, record it, then SIGSTOP it."""
    configured_target = str(environment.get("P450_INTERLOCK_TARGET", ""))
    if not configured_target:
        return {"armed": False, "reason": "INTERLOCK_DISABLED"}
    if not _exact_target(argv, configured_target):
        return {"armed": False, "reason": "NOT_EXACT_TARGET"}

    runtime_raw = environment.get("P450_HERMETIC_RUNTIME_ROOT")
    clean_devel_raw = environment.get("P450_HERMETIC_CLEAN_DEVEL")
    sentinel_raw = environment.get("P450_INTERLOCK_SENTINEL")
    audit_raw = environment.get("P450_RUNTIME_AUDIT_PATH")
    release_raw = environment.get("P450_INTERLOCK_RELEASE_TOKEN")
    resume_raw = environment.get("P450_INTERLOCK_RESUME_ACK")
    if not all((runtime_raw, clean_devel_raw, sentinel_raw, audit_raw,
                release_raw, resume_raw)):
        raise RuntimeError("interlock paths are incomplete")
    runtime_root = pathlib.Path(os.path.realpath(str(runtime_raw)))
    clean_devel = pathlib.Path(os.path.realpath(str(clean_devel_raw)))
    target = pathlib.Path(os.path.realpath(configured_target))
    sentinel = pathlib.Path(os.path.realpath(str(sentinel_raw)))
    audit_path = pathlib.Path(os.path.realpath(str(audit_raw)))
    release_path = pathlib.Path(os.path.realpath(str(release_raw)))
    resume_path = pathlib.Path(os.path.realpath(str(resume_raw)))
    if not _within(target, clean_devel):
        raise RuntimeError("interlock target escaped clean devel")
    if not _within(sentinel, runtime_root):
        raise RuntimeError("interlock sentinel escaped runtime root")
    for name, path in (("audit", audit_path), ("release", release_path),
                       ("resume", resume_path)):
        if not _within(path, runtime_root):
            raise RuntimeError(f"interlock {name} path escaped runtime root")
    if sentinel.exists() or sentinel.is_symlink():
        raise FileExistsError(sentinel)

    process_id = int(os.getpid() if pid is None else pid)
    identity = dict(identity_reader(process_id))
    if (identity.get("pid") != process_id or
            not isinstance(identity.get("start_time_ticks"), int)):
        raise RuntimeError("interlock process identity is incomplete")
    payload = {
        "schema_version": 1,
        "state": "ABOUT_TO_SIGSTOP",
        "wall_time": time.time(),
        "pid": process_id,
        "start_time_ticks": identity["start_time_ticks"],
        "proc_state_before_stop": identity.get("state"),
        "command": identity.get("command"),
        "target": str(target),
        "sentinel": str(sentinel),
        "challenge_nonce": secrets.token_hex(32),
    }
    atomic_write_json(sentinel, payload, overwrite=False)
    signal_sender(process_id, signal.SIGSTOP)

    # Execution resumes here only after an external SIGCONT.  Re-read this
    # PID/start-ticks identity and bind authorization to both immutable files.
    try:
        resumed_identity = dict(identity_reader(process_id))
        release = json.loads(release_path.read_text(encoding="utf-8"))
        audit = json.loads(audit_path.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        raise ResumeValidationError(
            f"release token or audit unavailable: {type(exc).__name__}: {exc}") from exc

    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    token_nonce = str(release.get("token_nonce", ""))
    checks = {
        "release_state": release.get("state") == "RELEASE_AUTHORIZED",
        "pid": release.get("pid") == process_id == resumed_identity.get("pid"),
        "start_time_ticks": (
            release.get("start_time_ticks") == identity["start_time_ticks"] ==
            resumed_identity.get("start_time_ticks")),
        "target": os.path.realpath(str(release.get("target", ""))) == str(target),
        "challenge_nonce": (
            release.get("challenge_nonce") == payload["challenge_nonce"]),
        "sentinel_sha256": release.get("sentinel_sha256") == digest(sentinel),
        "runtime_audit_sha256": (
            release.get("runtime_audit_sha256") == digest(audit_path)),
        "audit_complete": audit.get("complete") is True,
        "audit_gate_identity": (
            (audit.get("gate_identity") or {}).get("pid") == process_id and
            (audit.get("gate_identity") or {}).get("start_time_ticks") ==
            identity["start_time_ticks"] and
            os.path.realpath(str(
                (audit.get("gate_identity") or {}).get("target", ""))) ==
            str(target)),
        "token_nonce": (
            len(token_nonce) == 64 and
            all(character in "0123456789abcdef" for character in token_nonce)),
    }
    failed = sorted(key for key, value in checks.items() if not value)
    if failed:
        raise ResumeValidationError(
            "release token validation failed: " + ", ".join(failed))
    acknowledgement = {
        "schema_version": 1,
        "state": "RESUME_VALIDATED",
        "wall_time": time.time(),
        "pid": process_id,
        "start_time_ticks": identity["start_time_ticks"],
        "target": str(target),
        "challenge_nonce": payload["challenge_nonce"],
        "sentinel_sha256": digest(sentinel),
        "runtime_audit_sha256": digest(audit_path),
        "release_token_sha256": digest(release_path),
        "checks": checks,
    }
    atomic_write_json(resume_path, acknowledgement, overwrite=False)
    return {
        "armed": True, "reason": "RELEASED_BY_AUDITOR",
        "resume_validated": True, **payload,
    }


def arm_from_environment() -> None:
    """sitecustomize entry; non-targets are inert, targets fail closed."""
    configured_target = os.environ.get("P450_INTERLOCK_TARGET", "")
    if not _exact_target(sys.argv, configured_target):
        return
    try:
        arm_interlock(argv=sys.argv, environment=os.environ)
    except ResumeValidationError:
        # The process was already resumed once.  It must terminate rather than
        # execute any gate code or wait for a second release attempt.
        os._exit(78)
    except BaseException as exc:
        # An exception raised from sitecustomize is normally logged and ignored
        # by CPython.  A target gate must never continue toward t0 in that case.
        runtime = os.environ.get("P450_HERMETIC_RUNTIME_ROOT")
        if runtime:
            failure = pathlib.Path(runtime) / "audit" / (
                f"interlock-bootstrap-failure-{os.getpid()}.json")
            try:
                atomic_write_json(failure, {
                    "schema_version": 1,
                    "state": "BLOCKED",
                    "pid": os.getpid(),
                    "target": os.path.realpath(configured_target),
                    "error_type": type(exc).__name__,
                    "error": str(exc),
                    "wall_time": time.time(),
                }, overwrite=False)
            except BaseException:
                pass
        os.kill(os.getpid(), signal.SIGSTOP)
        os._exit(78)
