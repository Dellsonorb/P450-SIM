"""Auditable source, runtime, and artifact provenance helpers."""

from __future__ import annotations

import hashlib
import json
import os
import pathlib
import platform
import subprocess
import time
from typing import Any, Dict, Iterable, Mapping, Optional, Sequence


_GENERATED_PARTS = {".git", "__pycache__", ".pytest_cache"}
_GENERATED_SUFFIXES = {".pyc", ".pyo"}


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _ignored(relative: pathlib.Path) -> bool:
    if any(part in _GENERATED_PARTS for part in relative.parts):
        return True
    if relative.suffix in _GENERATED_SUFFIXES:
        return True
    return len(relative.parts) >= 2 and relative.parts[:2] == ("docs", "results")


def source_tree_hash(root: pathlib.Path) -> str:
    root = pathlib.Path(root).resolve()
    digest = hashlib.sha256()
    paths = sorted(path for path in root.rglob("*")
                   if path.is_file() and not path.is_symlink())
    for path in paths:
        relative = path.relative_to(root)
        if _ignored(relative):
            continue
        encoded = relative.as_posix().encode("utf-8")
        digest.update(encoded)
        digest.update(b"\0")
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        digest.update(b"\0")
    return digest.hexdigest()


def _git(repo: pathlib.Path, *arguments: str) -> str:
    return subprocess.check_output(
        ("git", "-C", str(repo), *arguments),
        stderr=subprocess.STDOUT, text=True, timeout=10.0).rstrip("\r\n")


def git_identity(repo: pathlib.Path) -> Dict[str, Any]:
    repo = pathlib.Path(repo).resolve()
    status = _git(repo, "status", "--porcelain=v1", "--untracked-files=all")
    dirty_paths = []
    for line in status.splitlines():
        path = line[3:] if len(line) >= 4 else line
        if " -> " in path:
            path = path.split(" -> ", 1)[1]
        dirty_paths.append(path.strip('"'))
    return {
        "root": str(repo),
        "head": _git(repo, "rev-parse", "HEAD"),
        "tree": _git(repo, "rev-parse", "HEAD^{tree}"),
        "branch": _git(repo, "rev-parse", "--abbrev-ref", "HEAD"),
        "clean": not dirty_paths,
        "dirty_paths": sorted(dirty_paths),
    }


def write_json(path: pathlib.Path, payload: Any) -> None:
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(
        json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8")
    os.replace(temporary, path)


def capture_command(command: Sequence[str], output_path: pathlib.Path,
                    timeout: float, environment: Optional[Mapping[str, str]] = None,
                    cwd: Optional[pathlib.Path] = None) -> Dict[str, Any]:
    started = time.time()
    env = os.environ.copy()
    if environment:
        env.update({str(key): str(value) for key, value in environment.items()})
    payload = {
        "command": list(command),
        "complete": False,
        "exit_code": None,
        "timed_out": False,
        "started_wall_time": started,
        "ended_wall_time": None,
        "output": "",
        "error": None,
    }
    try:
        result = subprocess.run(
            tuple(command), cwd=str(cwd) if cwd else None, env=env,
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, timeout=float(timeout),
            check=False)
        payload["exit_code"] = int(result.returncode)
        payload["output"] = result.stdout or ""
        payload["complete"] = result.returncode == 0
        if result.returncode != 0:
            payload["error"] = f"command exited {result.returncode}"
    except subprocess.TimeoutExpired as exc:
        output = exc.stdout or ""
        if isinstance(output, bytes):
            output = output.decode("utf-8", errors="replace")
        payload["output"] = output
        payload["timed_out"] = True
        payload["error"] = f"command timed out after {timeout} seconds"
    except (OSError, ValueError) as exc:
        payload["error"] = f"{type(exc).__name__}: {exc}"
    payload["ended_wall_time"] = time.time()
    write_json(output_path, payload)
    return payload


_CHILD_ENVIRONMENT_KEYS = (
    "ROS_MASTER_URI", "GAZEBO_MASTER_URI", "ROS_HOME", "ROS_LOG_DIR",
    "ROS_DISTRO", "PATH", "PYTHONPATH", "ROS_PACKAGE_PATH",
    "GAZEBO_MODEL_PATH", "GAZEBO_PLUGIN_PATH", "CMAKE_PREFIX_PATH",
)


def environment_identity(
        environment: Optional[Mapping[str, str]] = None) -> Dict[str, Any]:
    actual = os.environ if environment is None else environment
    uname = platform.uname()
    return {
        "hostname": uname.node,
        "system": uname.system,
        "release": uname.release,
        "machine": uname.machine,
        "python": platform.python_version(),
        "ros_distro": actual.get("ROS_DISTRO"),
        "gazebo_master_uri": actual.get("GAZEBO_MASTER_URI"),
        "ros_master_uri": actual.get("ROS_MASTER_URI"),
        "child_environment": {
            key: actual.get(key) for key in _CHILD_ENVIRONMENT_KEYS
        },
    }


def _plain_command(command: Sequence[str], timeout: float,
                   environment: Mapping[str, str]):
    env = os.environ.copy()
    env.update({str(key): str(value) for key, value in environment.items()})
    try:
        result = subprocess.run(
            tuple(command), env=env, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            timeout=timeout, check=False)
        return {
            "command": list(command), "exit_code": int(result.returncode),
            "complete": result.returncode == 0, "timed_out": False,
            "output": result.stdout or "",
        }
    except subprocess.TimeoutExpired as exc:
        output = exc.stdout or ""
        if isinstance(output, bytes):
            output = output.decode("utf-8", errors="replace")
        return {
            "command": list(command), "exit_code": None, "complete": False,
            "timed_out": True, "output": output,
        }
    except OSError as exc:
        return {
            "command": list(command), "exit_code": None, "complete": False,
            "timed_out": False, "output": "", "error": str(exc),
        }


def collect_runtime_snapshots(root: pathlib.Path,
                              environment: Mapping[str, str],
                              enabled: bool = True) -> Dict[str, Any]:
    """Capture the live ROS graph, parameters and sampled TF traffic."""
    root = pathlib.Path(root)
    root.mkdir(parents=True, exist_ok=True)
    paths = {
        "rosgraph": root / "rosgraph.txt",
        "tf": root / "tf.yaml",
        "parameters": root / "parameters.yaml",
    }
    if not enabled:
        status = {
            "complete": False,
            "reason": "capture_skipped",
            "captures": {name: {"complete": False, "reason": "capture_skipped"}
                         for name in paths},
        }
        for path in paths.values():
            path.write_text(
                json.dumps({"capture_skipped": True}, sort_keys=True) + "\n",
                encoding="utf-8")
        write_json(root / "snapshot-status.json", status)
        return status

    node_list = _plain_command(("rosnode", "list"), 5.0, environment)
    topic_list = _plain_command(("rostopic", "list", "-v"), 5.0, environment)
    parameters = _plain_command(("rosparam", "get", "/"), 12.0, environment)
    tf_static = _plain_command(
        ("rostopic", "echo", "-n", "1", "/tf_static"), 6.0, environment)
    tf_dynamic = _plain_command(
        ("rostopic", "echo", "-n", "5", "/tf"), 8.0, environment)
    paths["rosgraph"].write_text(
        "# rosnode list\n" + node_list.get("output", "") +
        "\n# rostopic list -v\n" + topic_list.get("output", ""),
        encoding="utf-8")
    paths["parameters"].write_text(parameters.get("output", ""), encoding="utf-8")
    paths["tf"].write_text(
        "# /tf_static\n" + tf_static.get("output", "") +
        "\n# /tf sampled messages\n" + tf_dynamic.get("output", ""),
        encoding="utf-8")
    captures = {
        "rosgraph": {
            "complete": node_list["complete"] and topic_list["complete"],
            "commands": [node_list, topic_list],
        },
        "parameters": parameters,
        "tf": {
            "complete": (bool(tf_static.get("output", "").strip()) and
                         bool(tf_dynamic.get("output", "").strip())),
            "commands": [tf_static, tf_dynamic],
        },
    }
    status = {
        "complete": all(item["complete"] for item in captures.values()),
        "reason": None,
        "captures": captures,
    }
    if not status["complete"]:
        status["reason"] = "one_or_more_runtime_snapshots_incomplete"
    write_json(root / "snapshot-status.json", status)
    return status


def artifact_index(root: pathlib.Path,
                   excluded: Iterable[str] = ("manifest.json", "SHA256SUMS")):
    root = pathlib.Path(root)
    excluded = set(excluded)
    records = []
    for path in sorted(item for item in root.rglob("*")
                       if item.is_file() and not item.is_symlink()):
        relative = path.relative_to(root).as_posix()
        if relative in excluded:
            continue
        records.append({
            "path": relative,
            "sha256": sha256_file(path),
            "size": path.stat().st_size,
        })
    return records


def seal_manifest(root: pathlib.Path, base_manifest: Mapping[str, Any]):
    root = pathlib.Path(root)
    manifest = dict(base_manifest)
    manifest["artifacts"] = artifact_index(root)
    write_json(root / "manifest.json", manifest)
    checksum_records = artifact_index(root, excluded=("SHA256SUMS",))
    lines = [f"{record['sha256']}  {record['path']}"
             for record in checksum_records]
    (root / "SHA256SUMS").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return manifest


def verify_sha256sums(root: pathlib.Path):
    root = pathlib.Path(root)
    failures = []
    checksum_file = root / "SHA256SUMS"
    for line in checksum_file.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        expected, relative = line.split("  ", 1)
        path = root / relative
        if not path.is_file() or sha256_file(path) != expected:
            failures.append(relative)
    return failures
