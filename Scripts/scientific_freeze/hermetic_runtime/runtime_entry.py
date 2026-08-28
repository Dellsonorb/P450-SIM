"""Derive runtime audit inputs from the frozen runner's real lineage."""

from __future__ import annotations

import os
import pathlib
import hashlib
import json
import sys
import time
from typing import Iterable, Mapping

from .paths import PathPolicy
from .preflight import (
    EnvironmentPreflightPolicy,
    evaluate_environment_preflight,
)
from .process_audit import RuntimeRequirements
from .process_audit import collect_proc_snapshots
from .atomic import atomic_write_json
from .runner_hooks import (
    HookConfiguration,
    RuntimeCheckpoint,
    install_runner_hooks,
)


_PREFLIGHT_REQUIRED_KEYS = (
    "PATH", "HOME", "ROS_HOME", "ROS_LOG_DIR", "XDG_CACHE_HOME",
    "TMPDIR", "GAZEBO_LOG_PATH", "PYTHONUSERBASE", "PYTHONPATH",
    "ROS_PACKAGE_PATH", "CMAKE_PREFIX_PATH", "LD_LIBRARY_PATH",
    "GAZEBO_MODEL_PATH", "GAZEBO_PLUGIN_PATH", "GAZEBO_RESOURCE_PATH",
    "P450_HERMETIC_PAPER_ROOT", "P450_HERMETIC_RUNTIME_ROOT",
    "P450_HERMETIC_REPO_ROOT", "P450_HERMETIC_CLEAN_DEVEL",
    "P450_HERMETIC_TOOLS_ROOT", "P450_PX4_ROOT",
    "P450_INTERLOCK_TARGET", "P450_INTERLOCK_SENTINEL",
    "P450_INTERLOCK_RELEASE_TOKEN", "P450_INTERLOCK_RESUME_ACK",
    "P450_RUNTIME_AUDIT_PATH", "P450_ENVIRONMENT_PREFLIGHT",
    "P450_HERMETIC_FORBIDDEN_ROOTS",
)
_PREFLIGHT_FORBIDDEN_KEYS = (
    "CONDA_PREFIX", "CONDA_DEFAULT_ENV", "CONDA_PROMPT_MODIFIER",
    "PYTHONHOME", "PYTHONNOUSERSITE", "VIRTUAL_ENV",
)
_PREFLIGHT_COLON_PATH_KEYS = (
    "PATH", "PYTHONPATH", "ROS_PACKAGE_PATH", "CMAKE_PREFIX_PATH",
    "LD_LIBRARY_PATH", "PKG_CONFIG_PATH", "GAZEBO_MODEL_PATH",
    "GAZEBO_PLUGIN_PATH", "GAZEBO_RESOURCE_PATH",
    "ROSLISP_PACKAGE_DIRECTORIES",
)
_PREFLIGHT_SCALAR_PATH_KEYS = (
    "SHELL", "HOME", "ROS_HOME", "ROS_LOG_DIR", "XDG_CACHE_HOME",
    "TMPDIR", "TEMP", "TMP", "GAZEBO_LOG_PATH", "PYTHONUSERBASE",
    "PYTHONPYCACHEPREFIX", "__GL_SHADER_DISK_CACHE_PATH",
    "CUDA_CACHE_PATH", "MESA_SHADER_CACHE_DIR", "PX4_LOG_DIR",
    "P450_HERMETIC_PAPER_ROOT", "P450_HERMETIC_RUNTIME_ROOT",
    "P450_HERMETIC_REPO_ROOT", "P450_HERMETIC_CLEAN_DEVEL",
    "P450_HERMETIC_TOOLS_ROOT", "P450_PX4_ROOT",
    "P450_FROZEN_RUNTIME_ROOT", "P450_PROMETHEUS_ROOT",
    "P450_SENSOR_OVERLAY_ROOT", "P450_SENSOR_OVERLAY_DEVEL",
    "P450_GROUND_AUTHORITY", "P450_GROUND_NOETIC_SOURCE",
    "P450_LEGACY_MODULES", "P450_INTERLOCK_TARGET",
    "P450_INTERLOCK_SENTINEL", "P450_INTERLOCK_RELEASE_TOKEN",
    "P450_INTERLOCK_RESUME_ACK", "P450_RUNTIME_AUDIT_PATH",
    "P450_ENVIRONMENT_PREFLIGHT",
)


def _required_environment_path(environment: Mapping[str, str], key: str):
    value = environment.get(key)
    if not value:
        raise RuntimeError(f"required hermetic environment is missing: {key}")
    path = pathlib.Path(os.path.realpath(str(value)))
    if not path.is_absolute():
        raise RuntimeError(f"required hermetic path is relative: {key}")
    return path


def _unique_lineage_environment(processes: Iterable[Mapping[str, object]],
                                key: str) -> str:
    values = sorted({
        str((process.get("environment", {}) or {}).get(key))
        for process in processes
        if (process.get("environment", {}) or {}).get(key)
    })
    if len(values) != 1:
        raise RuntimeError(
            f"adapter lineage has non-unique {key}: {values}")
    return values[0]


def derive_runtime_requirements(
        trial_dir: pathlib.Path,
        adapter_snapshot: Iterable[Mapping[str, object]],
        environment: Mapping[str, str]) -> RuntimeRequirements:
    snapshots = list(adapter_snapshot)
    ros_master_uri = _unique_lineage_environment(
        snapshots, "ROS_MASTER_URI")
    gazebo_master_uri = _unique_lineage_environment(
        snapshots, "GAZEBO_MASTER_URI")
    runtime_root = _required_environment_path(
        environment, "P450_HERMETIC_RUNTIME_ROOT")
    repo_root = _required_environment_path(
        environment, "P450_HERMETIC_REPO_ROOT")
    clean_devel = _required_environment_path(
        environment, "P450_HERMETIC_CLEAN_DEVEL")
    px4_root = _required_environment_path(environment, "P450_PX4_ROOT")
    gate_target = _required_environment_path(
        environment, "P450_INTERLOCK_TARGET")
    return RuntimeRequirements(
        ros_master_uri=ros_master_uri,
        gazebo_master_uri=gazebo_master_uri,
        runtime_root=runtime_root,
        trial_dir=pathlib.Path(trial_dir),
        repo_root=repo_root,
        clean_devel=clean_devel,
        px4_executable=(
            px4_root / "build/amovlab_sitl_default/bin/px4"),
        stable_world=pathlib.Path(trial_dir) / "raw/world-stable.sdf",
        gate_target=gate_target,
        gzserver_wrapper=pathlib.Path(
            "/opt/ros/noetic/lib/gazebo_ros/gzserver"),
        gzserver_wrapper_executable=pathlib.Path("/bin/sh"),
        gzserver_payload=pathlib.Path("/usr/bin/gzserver"),
    )


def _recordable_environment_key(key: str) -> bool:
    return (key in {
        "PATH", "PYTHONPATH", "CMAKE_PREFIX_PATH", "LD_LIBRARY_PATH",
        "PKG_CONFIG_PATH", "HOME", "SHELL", "TMPDIR", "TEMP", "TMP",
        "XDG_CACHE_HOME", "XDG_RUNTIME_DIR", "DISPLAY", "XAUTHORITY",
        "PYTHONUSERBASE", "PYTHONPYCACHEPREFIX",
        "__GL_SHADER_DISK_CACHE_PATH", "CUDA_CACHE_PATH",
        "MESA_SHADER_CACHE_DIR", "PX4_LOG_DIR",
    } or key.startswith(("ROS_", "GAZEBO_", "P450_")))


def build_environment_preflight(
        environment: Mapping[str, str], *,
        working_directory: pathlib.Path | None = None):
    """Return a fail-closed audit suitable for writing before roscore."""
    configuration_errors = []
    try:
        paper_root = pathlib.Path(os.path.realpath(
            str(environment["P450_HERMETIC_PAPER_ROOT"])))
    except KeyError:
        paper_root = pathlib.Path("/__missing_paper_root__")
        configuration_errors.append("P450_HERMETIC_PAPER_ROOT_MISSING")
    raw_forbidden = environment.get("P450_HERMETIC_FORBIDDEN_ROOTS", "")
    forbidden_roots = tuple(
        pathlib.Path(os.path.realpath(value))
        for value in raw_forbidden.split(os.pathsep) if value)
    if not forbidden_roots:
        configuration_errors.append("FORBIDDEN_ROOTS_MISSING")
    path_policy = PathPolicy(
        project_root=paper_root,
        system_roots=(pathlib.Path("/opt/ros/noetic"),
                      pathlib.Path("/usr"), pathlib.Path("/lib")),
        forbidden_roots=forbidden_roots,
    )
    policy = EnvironmentPreflightPolicy(
        required_keys=_PREFLIGHT_REQUIRED_KEYS,
        forbidden_keys=_PREFLIGHT_FORBIDDEN_KEYS,
        colon_path_keys=_PREFLIGHT_COLON_PATH_KEYS,
        scalar_path_keys=_PREFLIGHT_SCALAR_PATH_KEYS,
        path_policy=path_policy,
    )
    base = evaluate_environment_preflight(environment, policy)
    cwd_audit = path_policy.inspect(str(
        pathlib.Path.cwd() if working_directory is None else
        working_directory))
    historical_hits = []
    for key, raw_value in sorted(environment.items()):
        if key == "P450_HERMETIC_FORBIDDEN_ROOTS":
            continue
        value = str(raw_value)
        for root in forbidden_roots:
            root_string = str(root)
            if (value == root_string or value.startswith(root_string + os.sep) or
                    root_string in value):
                historical_hits.append({
                    "key": key, "value": value,
                    "forbidden_root": root_string,
                })
    complete = (base["complete"] and cwd_audit["allowed"] and
                not historical_hits and not configuration_errors)
    return {
        "schema_version": 1,
        "audit_wall_time": time.time(),
        "complete": complete,
        "missing_required_keys": base["missing_required_keys"],
        "present_forbidden_keys": base["present_forbidden_keys"],
        "configuration_errors": configuration_errors,
        "path_audit": base["path_audit"],
        "working_directory": cwd_audit,
        "historical_path_hit_count": len(historical_hits),
        "historical_path_hits": historical_hits,
        "recorded_environment": {
            key: str(value) for key, value in sorted(environment.items())
            if (key != "P450_HERMETIC_FORBIDDEN_ROOTS" and
                _recordable_environment_key(key))
        },
    }


def build_startup_probe(environment: Mapping[str, str], *,
                        usercustomize_path: pathlib.Path,
                        find_node, python_version: str):
    """Prove the pre-exec hook and exact clean catkin wrapper before spawn."""
    user_base = pathlib.Path(environment.get("PYTHONUSERBASE", ""))
    expected_hook = (user_base / "lib" / f"python{python_version}" /
                     "site-packages/usercustomize.py")
    target = pathlib.Path(os.path.realpath(str(
        environment.get("P450_INTERLOCK_TARGET", ""))))
    errors = []
    try:
        candidates = [pathlib.Path(os.path.realpath(str(path))) for path in
                      find_node("aerial_ground_bridge",
                                "shared_world_preflight_gate.py")]
    except BaseException as exc:
        candidates = []
        errors.append(f"find_node: {type(exc).__name__}: {exc}")
    loaded = pathlib.Path(os.path.realpath(str(usercustomize_path)))
    checks = {
        "hook_loaded_exact": loaded == expected_hook.resolve(),
        "hook_file_present": expected_hook.is_file(),
        "target_file_present": target.is_file(),
        "target_executable": target.is_file() and os.access(target, os.X_OK),
        "find_node_nonempty": bool(candidates),
        "find_node_first_exact": bool(candidates and candidates[0] == target),
    }
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
    return {
        "schema_version": 1,
        "audit_wall_time": time.time(),
        "complete": all(checks.values()) and not errors,
        "checks": checks,
        "errors": errors,
        "python_version": python_version,
        "loaded_usercustomize": str(loaded),
        "expected_usercustomize": str(expected_hook.resolve()),
        "usercustomize_sha256": digest(expected_hook),
        "expected_gate_target": str(target),
        "gate_target_sha256": digest(target),
        "find_node_candidates": [str(path) for path in candidates],
    }


def _checkpoint_from_environment(trial_dir, adapter_snapshot, environment):
    requirements = derive_runtime_requirements(
        trial_dir, adapter_snapshot, environment)
    paper_root = _required_environment_path(
        environment, "P450_HERMETIC_PAPER_ROOT")
    forbidden = tuple(
        pathlib.Path(os.path.realpath(value)) for value in
        environment.get("P450_HERMETIC_FORBIDDEN_ROOTS", "").split(os.pathsep)
        if value)
    if not forbidden:
        raise RuntimeError("runtime checkpoint has no forbidden path roots")
    path_policy = PathPolicy(
        project_root=paper_root,
        system_roots=(pathlib.Path("/opt/ros/noetic"), pathlib.Path("/usr"),
                      pathlib.Path("/lib")),
        forbidden_roots=forbidden)
    return RuntimeCheckpoint(
        requirements=requirements,
        path_policy=path_policy,
        sentinel_path=_required_environment_path(
            environment, "P450_INTERLOCK_SENTINEL"),
        runtime_evidence_path=_required_environment_path(
            environment, "P450_RUNTIME_AUDIT_PATH"),
        trial_evidence_path=pathlib.Path(trial_dir) / "runtime-environment.json",
        release_token_path=_required_environment_path(
            environment, "P450_INTERLOCK_RELEASE_TOKEN"),
        trial_release_token_path=(
            pathlib.Path(trial_dir) / "interlock-release.json"),
        resume_ack_path=_required_environment_path(
            environment, "P450_INTERLOCK_RESUME_ACK"),
        trial_resume_ack_path=(
            pathlib.Path(trial_dir) / "interlock-resume.json"),
        proc_collector=collect_proc_snapshots,
    )


def _module_under(path, roots):
    resolved = pathlib.Path(path).resolve()
    return any(
        resolved == root or str(resolved).startswith(str(root) + os.sep)
        for root in roots)


def main(argv=None):
    """Run the unchanged benchmark runner only after hermetic preflight."""
    environment = dict(os.environ)
    preflight_path = _required_environment_path(
        environment, "P450_ENVIRONMENT_PREFLIGHT")
    preflight = build_environment_preflight(environment)
    atomic_write_json(preflight_path, preflight, overwrite=False)
    if not preflight["complete"]:
        print(json.dumps(preflight, indent=2, sort_keys=True), file=sys.stderr)
        return 2

    try:
        import usercustomize
        import roslib.packages
        python_version = f"{sys.version_info.major}.{sys.version_info.minor}"
        probe = build_startup_probe(
            environment,
            usercustomize_path=pathlib.Path(usercustomize.__file__),
            find_node=roslib.packages.find_node,
            python_version=python_version)
    except BaseException as exc:
        probe = {
            "schema_version": 1, "complete": False,
            "errors": [f"{type(exc).__name__}: {exc}"],
        }
    probe_path = pathlib.Path(
        environment["P450_HERMETIC_RUNTIME_ROOT"]) / (
            "audit/startup-hook-probe.json")
    atomic_write_json(probe_path, probe, overwrite=False)
    if not probe.get("complete"):
        print(json.dumps(probe, indent=2, sort_keys=True), file=sys.stderr)
        return 2

    from paper_benchmark import lifecycle, runner
    repo_root = _required_environment_path(
        environment, "P450_HERMETIC_REPO_ROOT")
    clean_devel = _required_environment_path(
        environment, "P450_HERMETIC_CLEAN_DEVEL")
    allowed_module_roots = (repo_root, clean_devel)
    if not (_module_under(runner.__file__, allowed_module_roots) and
            _module_under(lifecycle.__file__, allowed_module_roots)):
        print("candidate runner modules escaped clean source/devel", file=sys.stderr)
        return 2
    install_runner_hooks(
        runner, lifecycle,
        HookConfiguration(
            preflight_path=preflight_path,
            adapter_name="task_aware_frozen_baseline",
            checkpoint_factory=lambda trial_dir, snapshot: (
                _checkpoint_from_environment(
                    trial_dir, snapshot, environment)),
            canonical_repo_root=repo_root,
            expected_adapter_path=(
                repo_root / "Modules/system_baseline_freeze/scripts" /
                "run_baseline_smoke.bash"),
            additional_json_evidence={
                "startup-hook-probe.json": probe_path,
            }))
    return runner.main(argv)
