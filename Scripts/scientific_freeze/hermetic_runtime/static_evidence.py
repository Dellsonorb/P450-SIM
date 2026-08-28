"""Pure collectors for static scientific-freeze evidence."""

from __future__ import annotations

import hashlib
import json
import os
import pathlib
import re
import subprocess
from collections.abc import Mapping


def _sha256(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def audit_artifact_lock(repo_root: pathlib.Path,
                        manifest_path: pathlib.Path):
    repo = pathlib.Path(repo_root).resolve(strict=True)
    manifest = pathlib.Path(manifest_path).resolve(strict=True)
    payload = json.loads(manifest.read_text(encoding="utf-8"))
    files = payload.get("files") if isinstance(payload, Mapping) else None
    if not isinstance(files, Mapping):
        raise ValueError("artifact lock files must be an object")
    matched = []
    missing = []
    mismatched = []
    unsafe = []
    for relative, expected in sorted(files.items()):
        pure = pathlib.PurePosixPath(str(relative))
        if pure.is_absolute() or ".." in pure.parts:
            unsafe.append(str(relative))
            continue
        path = repo.joinpath(*pure.parts)
        if path.is_symlink() or not path.is_file():
            missing.append(str(relative))
        elif not isinstance(expected, str) or _sha256(path) != expected:
            mismatched.append(str(relative))
        else:
            matched.append(str(relative))
    complete = not missing and not mismatched and not unsafe
    return {
        "complete": complete,
        "manifest_path": str(manifest),
        "manifest_sha256": _sha256(manifest),
        "expected_file_count": len(files),
        "matched_file_count": len(matched),
        "missing": missing,
        "mismatched": mismatched,
        "unsafe": unsafe,
    }


def absolute_sha256sum_tree_digest(root: pathlib.Path):
    """Reproduce absolute-path `find|sort|sha256sum|sha256sum` evidence."""
    base = pathlib.Path(root).resolve(strict=True)
    files = sorted(
        path for path in base.rglob("*")
        if path.is_file() and not path.is_symlink())
    lines = b"".join(
        _sha256(path).encode("ascii") + b"  " +
        str(path).encode("utf-8") + b"\n" for path in files)
    return {
        "path": str(base),
        "algorithm": (
            "absolute-find-regular-files-NUL-sort-sha256sum-lines-sha256"),
        "digest_sha256": hashlib.sha256(lines).hexdigest(),
        "regular_file_count": len(files),
        "regular_file_bytes": sum(path.stat().st_size for path in files),
    }


def parse_unittest_log(text: str):
    run_counts = [int(value) for value in re.findall(
        r"^Ran ([0-9]+) tests? in ", text, flags=re.MULTILINE)]
    okay_groups = len(re.findall(
        r"^OK(?: \([^\n]*\))?$", text, flags=re.MULTILINE))
    failed_groups = len(re.findall(
        r"^FAILED(?: \([^\n]*\))?$", text, flags=re.MULTILINE))
    error_groups = len(re.findall(
        r"^FAILED .*errors=", text, flags=re.MULTILINE))
    complete = bool(run_counts) and okay_groups == len(run_counts) and not (
        failed_groups or error_groups)
    return {
        "complete": complete,
        "passed": sum(run_counts) if complete else 0,
        "failed": failed_groups + error_groups if not complete else 0,
        "test_groups": len(run_counts),
        "ok_groups": okay_groups,
        "ran_counts": run_counts,
    }


def git_source_freeze(repo_root: pathlib.Path, *, expected_commit: str,
                      expected_tree: str):
    repo = pathlib.Path(repo_root).resolve(strict=True)

    def git(*arguments):
        return subprocess.run(
            ("git", "-C", str(repo), *arguments), check=True,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True).stdout.strip()

    head = git("rev-parse", "HEAD")
    tree = git("rev-parse", "HEAD^{tree}")
    status = git("status", "--porcelain=v1", "--untracked-files=all")
    status_lines = len(status.splitlines()) if status else 0
    ground_status = git(
        "status", "--porcelain=v1", "--untracked-files=all", "--", "Ground")
    complete = (
        head == expected_commit and tree == expected_tree and
        status_lines == 0 and not ground_status)
    return {
        "complete": complete,
        "repo_root": str(repo),
        "head": head,
        "tree": tree,
        "status_lines": status_lines,
        "ground_clean": not ground_status,
        "m1_m5_ground_frozen": complete,
    }


def du_apparent_bytes(path: pathlib.Path) -> int:
    output = subprocess.run(
        ("du", "-sb", str(pathlib.Path(path).resolve(strict=True))),
        check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True).stdout
    return int(output.split(None, 1)[0])
