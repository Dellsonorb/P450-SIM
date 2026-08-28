#!/usr/bin/python3
"""Versioned repair checks for artifact symlinks and adapter provenance."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import pathlib
import stat
import tempfile
from typing import Any, Dict, Iterable, Mapping


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def collect_regular_artifact_records(
        root: pathlib.Path, *, excluded: Iterable[str] = ()):
    """Match the frozen producer: regular files only, never symlinks."""
    base = pathlib.Path(root)
    excluded_set = set(excluded)
    records = []
    for path in sorted(base.rglob("*")):
        relative = path.relative_to(base).as_posix()
        if (relative in excluded_set or path.is_symlink() or
                not path.is_file()):
            continue
        mode = path.stat().st_mode
        if not stat.S_ISREG(mode):
            continue
        records.append({
            "path": relative,
            "sha256": sha256_file(path),
            "size": path.stat().st_size,
        })
    return records


def audit_symlink_contract(trial: pathlib.Path, paper_root: pathlib.Path,
                           repo_root: pathlib.Path) -> Dict[str, Any]:
    trial = pathlib.Path(trial).resolve(strict=True)
    paper = pathlib.Path(paper_root).resolve(strict=True)
    repo = pathlib.Path(repo_root).resolve(strict=True)
    failures = []
    links = []
    for path in sorted(trial.rglob("*")):
        if not path.is_symlink():
            continue
        relative = path.relative_to(trial).as_posix()
        record = {"path": relative, "link_text": os.readlink(str(path))}
        try:
            target = path.resolve(strict=True)
            record["resolved_target"] = str(target)
        except (FileNotFoundError, RuntimeError, OSError) as error:
            record["error"] = f"{type(error).__name__}: {error}"
            failures.append(f"BROKEN_OR_LOOPING_SYMLINK:{relative}")
            links.append(record)
            continue
        parts = pathlib.PurePosixPath(relative).parts
        source_libexec_index = (
            parts.index("source-libexec")
            if "source-libexec" in parts else None)
        is_source_libexec = source_libexec_index is not None
        allowed_root = repo if is_source_libexec else paper
        if not _within(target, allowed_root):
            failures.append(f"SYMLINK_TARGET_ESCAPE:{relative}")
        if is_source_libexec:
            suffix = parts[source_libexec_index + 1:]
            if (len(suffix) != 3 or suffix[:2] !=
                    ("lib", "brick_aerial_perception")):
                failures.append(
                    f"SOURCE_LIBEXEC_PATH_UNDECLARED:{relative}")
            else:
                expected = (repo / "Modules/brick_aerial_perception/scripts" /
                            suffix[2]).resolve(strict=False)
                record["expected_target"] = str(expected)
                if target != expected:
                    failures.append(
                        f"SOURCE_LIBEXEC_TARGET_MISMATCH:{relative}")
        links.append(record)
    return {"complete": not failures, "failures": failures,
            "symlink_count": len(links), "symlinks": links}


def _exact_regular_executable(path: pathlib.Path) -> pathlib.Path:
    raw = pathlib.Path(path)
    if not raw.is_absolute() or raw.is_symlink():
        raise ValueError(f"adapter is not an absolute non-symlink path: {raw}")
    resolved = raw.resolve(strict=True)
    if raw != resolved or not stat.S_ISREG(resolved.stat().st_mode):
        raise ValueError(f"adapter is not an exact regular file: {raw}")
    if not os.access(str(resolved), os.X_OK):
        raise ValueError(f"adapter is not executable: {resolved}")
    return resolved


def audit_adapter_contract(
        manifest: Mapping[str, Any], repo_root: pathlib.Path,
        expected_adapter: pathlib.Path,
        candidate_sha: str) -> Dict[str, Any]:
    failures = []
    repo = pathlib.Path(repo_root).resolve(strict=True)
    expected = _exact_regular_executable(expected_adapter)
    exact_command = manifest.get("exact_command") or []
    observed = None
    try:
        observed = _exact_regular_executable(pathlib.Path(exact_command[0]))
    except (IndexError, TypeError, ValueError, OSError) as error:
        failures.append(f"INVALID_EXACT_COMMAND:{error}")
    if manifest.get("adapter") != "task_aware":
        failures.append("ADAPTER_SCHEMA_NAME_MISMATCH")
    if observed is not None and observed != expected:
        failures.append("ADAPTER_COMMAND_NOT_EXPECTED")
    if observed is not None and not _within(observed, repo):
        failures.append("ADAPTER_COMMAND_OUTSIDE_REPO")

    processes = (manifest.get("teardown") or {}).get("processes") or []
    adapters = [item for item in processes
                if item.get("name") == "task_aware_frozen_baseline"]
    teardown_observed = None
    if len(adapters) != 1:
        failures.append("ADAPTER_PROCESS_COUNT_MISMATCH")
    else:
        teardown_command = adapters[0].get("command") or []
        try:
            teardown_observed = _exact_regular_executable(
                pathlib.Path(teardown_command[0]))
        except (IndexError, TypeError, ValueError, OSError) as error:
            failures.append(
                f"INVALID_TEARDOWN_ADAPTER_COMMAND:{error}")
        if (teardown_observed is not None and
                (observed is None or teardown_observed != observed or
                 teardown_observed != expected)):
            failures.append("ADAPTER_PROCESS_COMMAND_MISMATCH")

    identity = manifest.get("adapter_runtime_identity") or {}
    try:
        identity_root = pathlib.Path(identity.get("root", "")).resolve(
            strict=True)
    except (FileNotFoundError, RuntimeError, OSError):
        identity_root = None
    if identity_root != repo:
        failures.append("ADAPTER_IDENTITY_ROOT_MISMATCH")
    if identity.get("head") != candidate_sha or identity.get("clean") is not True:
        failures.append("ADAPTER_IDENTITY_SHA_OR_CLEANLINESS_MISMATCH")
    return {
        "complete": not failures,
        "failures": failures,
        "schema_adapter": manifest.get("adapter"),
        "expected_adapter": str(expected),
        "observed_adapter": str(observed) if observed else None,
        "teardown_observed_adapter": (
            str(teardown_observed) if teardown_observed else None),
        "adapter_process_count": len(adapters),
        "identity_root": str(identity_root) if identity_root else None,
    }


def audit_sha256sums(trial: pathlib.Path) -> Dict[str, Any]:
    trial = pathlib.Path(trial)
    index = trial / "SHA256SUMS"
    failures = []
    listed = {}
    for line_number, line in enumerate(
            index.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            expected, relative = line.split("  ", 1)
        except ValueError:
            failures.append(f"MALFORMED_LINE:{line_number}")
            continue
        path = trial / relative
        pure = pathlib.PurePosixPath(relative)
        if pure.is_absolute() or ".." in pure.parts or relative in listed:
            failures.append(f"UNSAFE_OR_DUPLICATE_PATH:{relative}")
        elif path.is_symlink() or not path.is_file():
            failures.append(f"INDEXED_PATH_NOT_REGULAR:{relative}")
        else:
            listed[relative] = expected
            if sha256_file(path) != expected:
                failures.append(f"DIGEST_MISMATCH:{relative}")
    actual = {item["path"] for item in collect_regular_artifact_records(
        trial, excluded={"SHA256SUMS"})}
    for relative in sorted(actual - set(listed)):
        failures.append(f"UNINDEXED_REGULAR_FILE:{relative}")
    for relative in sorted(set(listed) - actual):
        failures.append(f"INDEXED_FILE_MISSING:{relative}")
    return {"complete": not failures, "failures": failures,
            "indexed_regular_file_count": len(listed),
            "actual_regular_file_count": len(actual)}


def _atomic_write(path: pathlib.Path, value: Mapping[str, Any]) -> None:
    body = (json.dumps(value, indent=2, sort_keys=True, allow_nan=False) +
            "\n").encode("utf-8")
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=f".{path.name}.", dir=str(path.parent))
    temporary_path = pathlib.Path(temporary)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(body)
            stream.flush()
            os.fsync(stream.fileno())
        os.link(str(temporary_path), str(path))
        temporary_path.unlink()
    finally:
        try:
            temporary_path.unlink()
        except FileNotFoundError:
            pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", type=pathlib.Path, required=True)
    parser.add_argument("--paper-root", type=pathlib.Path, required=True)
    parser.add_argument("--repo-root", type=pathlib.Path, required=True)
    parser.add_argument("--expected-adapter", type=pathlib.Path, required=True)
    parser.add_argument("--candidate-sha", required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    args = parser.parse_args()
    manifest = json.loads((args.trial / "manifest.json").read_text(
        encoding="utf-8"))
    checks = {
        "artifact_sha256sums": audit_sha256sums(args.trial),
        "symlink_contract": audit_symlink_contract(
            args.trial, args.paper_root, args.repo_root),
        "adapter_contract": audit_adapter_contract(
            manifest, args.repo_root, args.expected_adapter,
            args.candidate_sha),
    }
    report = {"schema_version": 1,
              "complete": all(item["complete"] for item in checks.values()),
              "checks": checks}
    _atomic_write(args.output, report)
    return 0 if report["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
