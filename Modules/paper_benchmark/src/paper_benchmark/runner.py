"""Single-trial orchestration for the S1 benchmark milestone."""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import socket
import sys
import time
from dataclasses import dataclass
from typing import Any, Mapping, Optional

import yaml

from .adapters import (
    AdapterRegistry,
    FrozenAdapter,
    TASK_AWARE_SOURCE_ROOTS,
)
from .lifecycle import (
    LifecycleJournal,
    ProcessSupervisor,
    allocate_port_bundle,
    grade_execution,
    prepare_trial_directory,
)
from .metrics import normalize_task_aware
from .provenance import (
    collect_runtime_snapshots,
    environment_identity,
    git_identity,
    seal_manifest,
    source_tree_hash,
    write_json,
)
from .schema import load_baselines, load_scenario


REQUIRED_FROZEN_NODES = frozenset({
    "/gazebo", "/uav1/mavros", "/m1_aerial_brick_pose",
    "/m5_aerial_traversability", "/task_aware_approach", "/move_base",
    "/brick_pick_node", "/robot_state_publisher",
})


@dataclass(frozen=True)
class TrialConfig:
    scenario_path: pathlib.Path
    baseline_path: pathlib.Path
    trial_dir: pathlib.Path
    repo_root: pathlib.Path
    mode: str = "benchmark"
    gui: bool = False
    startup_timeout: float = 180.0
    task_timeout: float = 660.0
    capture_runtime: bool = True


@dataclass(frozen=True)
class ValidatedTrial:
    scenario: Any
    baselines: Any
    adapter: FrozenAdapter
    repository: Mapping[str, Any]


@dataclass(frozen=True)
class TrialOutcome:
    manifest: Mapping[str, Any]
    exit_code: int


def resolve_trial_directory(trial_dir: pathlib.Path,
                            artifact_root: Optional[pathlib.Path] = None):
    """Resolve a trial path while preventing escape from external storage."""
    trial_dir = pathlib.Path(trial_dir)
    if artifact_root is None:
        return trial_dir
    if trial_dir.is_absolute() or ".." in trial_dir.parts:
        raise ValueError(
            "--trial-dir must be a safe relative path with --artifact-root")
    root = pathlib.Path(artifact_root).expanduser().resolve()
    resolved = (root / trial_dir).resolve()
    try:
        resolved.relative_to(root)
    except ValueError as exc:
        raise ValueError("trial directory escapes --artifact-root") from exc
    return resolved


def validate_trial(config: TrialConfig,
                   adapter: Optional[FrozenAdapter] = None) -> ValidatedTrial:
    if config.mode not in ("benchmark", "development"):
        raise ValueError("mode must be benchmark or development")
    if config.startup_timeout <= 0.0 or config.task_timeout <= 0.0:
        raise ValueError("timeouts must be positive")
    scenario = load_scenario(pathlib.Path(config.scenario_path))
    baselines = load_baselines(pathlib.Path(config.baseline_path))
    method = scenario.data["task"]["method"]
    configured_adapter = baselines.data["methods"][method]["adapter"]
    resolved = adapter or AdapterRegistry().resolve(method)
    if resolved.adapter_name != configured_adapter:
        raise ValueError(
            f"adapter mismatch: configuration={configured_adapter}, "
            f"runtime={resolved.adapter_name}")
    resolved.validate(scenario.data)
    repository = git_identity(pathlib.Path(config.repo_root))
    return ValidatedTrial(scenario, baselines, resolved, repository)


def _wait_for_tcp(port: int, timeout: float) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.settimeout(0.2)
            if probe.connect_ex(("127.0.0.1", int(port))) == 0:
                return
        time.sleep(0.05)
    raise TimeoutError(f"TCP port {port} did not become ready")


def _port_open(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.settimeout(0.2)
        return probe.connect_ex(("127.0.0.1", int(port))) == 0


def _network_port_available(protocol: str, port: int) -> bool:
    socket_type = socket.SOCK_STREAM if protocol == "tcp" else socket.SOCK_DGRAM
    with socket.socket(socket.AF_INET, socket_type) as probe:
        try:
            probe.bind(("0.0.0.0", int(port)))
        except OSError:
            return False
    return True


def _audit_fixed_ports(entries):
    audit = []
    for entry in entries or ():
        protocol = str(entry["protocol"])
        port = int(entry["port"])
        audit.append({
            "protocol": protocol,
            "port": port,
            "role": entry.get("role"),
            "available": _network_port_available(protocol, port),
        })
    return audit


def wait_for_port_release(entries, timeout=15.0, poll_interval=0.10):
    """Wait a bounded interval for fixed runtime ports to become bindable."""
    if float(timeout) < 0.0 or float(poll_interval) <= 0.0:
        raise ValueError("port release timing must be non-negative")
    entries = tuple(entries or ())
    started = time.monotonic()
    probe_count = 0
    ports = []
    while True:
        probe_count += 1
        ports = _audit_fixed_ports(entries)
        complete = all(item["available"] for item in ports)
        elapsed = time.monotonic() - started
        if complete or elapsed >= float(timeout):
            return {
                "complete": complete,
                "elapsed": elapsed,
                "probe_count": probe_count,
                "ports": ports,
            }
        time.sleep(min(float(poll_interval),
                       max(0.0, float(timeout) - elapsed)))


def _read_json(path: pathlib.Path):
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise RuntimeError(f"invalid terminal artifact {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise RuntimeError(f"terminal artifact must contain an object: {path}")
    return value


def graph_ready(nodes, required_nodes=REQUIRED_FROZEN_NODES) -> bool:
    return frozenset(required_nodes).issubset(
        {str(node).strip() for node in nodes})


def extract_aerial_map_metrics(path: pathlib.Path):
    try:
        audit = _read_json(path)
        snapshots = audit.get("view_snapshots")
        if not isinstance(snapshots, Mapping) or not snapshots:
            return None
        latest = max(snapshots.values(), key=lambda item: int(item["stamp_ns"]))
        width, height = int(latest["width"]), int(latest["height"])
        free = int(latest["free_count"])
        occupied = int(latest["occupied_count"])
        unknown = int(latest["unknown_count"])
        total = width * height
        if (width <= 0 or height <= 0 or min(free, occupied, unknown) < 0 or
                free + occupied + unknown != total):
            return None
        return {
            "coverage": float(free + occupied) / total,
            "free_ratio": float(free) / total,
            "occupied_ratio": float(occupied) / total,
            "unknown_ratio": float(unknown) / total,
        }
    except (KeyError, TypeError, ValueError, RuntimeError):
        return None


def validate_provenance_bundle(
        scenario_id: str, runtime_identity: Mapping[str, Any],
        raw_provenance: Mapping[str, Any],
        environment_record: Mapping[str, Any],
        isolation_environment: Mapping[str, str],
        process_snapshot):
    source_roots = runtime_identity.get("source_roots")
    external = runtime_identity.get("external_components")
    child_environment = environment_record.get("child_environment")
    required_roots = set(runtime_identity.get(
        "required_source_roots") or TASK_AWARE_SOURCE_ROOTS)
    required_external = set(runtime_identity.get(
        "required_external_components") or (
            "px4", "prometheus", "p450_sensors_overlay",
            "ground_authority", "ground_noetic_source"))
    sources_complete = (
        isinstance(source_roots, Mapping) and
        set(source_roots) == required_roots and
        all(isinstance(item, Mapping) and
            item.get("equivalent") is True and
            item.get("publication_sha256") == item.get("runtime_sha256") and
            bool(item.get("runtime_sha256"))
            for item in source_roots.values()))
    external_complete = (
        isinstance(external, Mapping) and
        set(external) == required_external and
        all(isinstance(item, Mapping) and bool(item.get("head")) and
            bool(item.get("tree")) and isinstance(item.get("dirty_paths"), list)
            for item in external.values()) and
        all(name not in required_external or
            (isinstance(external[name].get("runtime_artifact"), Mapping) and
             bool(external[name]["runtime_artifact"].get("sha256")) and
             int(external[name]["runtime_artifact"].get("size", 0)) > 0)
            for name in ("px4", "prometheus", "p450_sensors_overlay")))
    version_fields = (
        "ros_distro", "gazebo_version", "moveit_version", "p450_source_sha256")
    checks = {
        "runtime_source_roots": sources_complete,
        "external_components": external_complete,
        "scenario_id": raw_provenance.get("scenario_id") == scenario_id,
        "runtime_commit": (
            bool(runtime_identity.get("head")) and
            raw_provenance.get("git_head") == runtime_identity.get("head")),
        "ground_commits": (
            isinstance(external, Mapping) and
            raw_provenance.get("ground_authority_commit") ==
            (external.get("ground_authority") or {}).get("head") and
            raw_provenance.get("ground_commit") ==
            (external.get("ground_noetic_source") or {}).get("head")),
        "ground_source_hash": (
            not isinstance(external, Mapping) or
            not (external.get("ground_noetic_source") or {}).get(
                "selected_source_sha256") or
            raw_provenance.get("ground_source_sha256") ==
            external["ground_noetic_source"]["selected_source_sha256"]),
        "runtime_versions": all(bool(raw_provenance.get(key))
                                for key in version_fields),
        "child_environment": (
            isinstance(child_environment, Mapping) and
            all(child_environment.get(key) == isolation_environment.get(key)
                for key in ("ROS_MASTER_URI", "GAZEBO_MASTER_URI")) and
            environment_record.get("ros_master_uri") ==
            isolation_environment.get("ROS_MASTER_URI") and
            environment_record.get("gazebo_master_uri") ==
            isolation_environment.get("GAZEBO_MASTER_URI")),
        "runtime_process_environment": (
            isinstance(process_snapshot, list) and bool(process_snapshot) and
            any("roslaunch" in " ".join(item.get("command") or [])
                for item in process_snapshot) and
            all((item.get("environment") or {}).get("ROS_MASTER_URI") ==
                isolation_environment.get("ROS_MASTER_URI") and
                (item.get("environment") or {}).get("GAZEBO_MASTER_URI") ==
                isolation_environment.get("GAZEBO_MASTER_URI")
                for item in process_snapshot)),
    }
    return {
        "complete": all(checks.values()),
        "checks": checks,
        "raw_versions": {
            key: raw_provenance.get(key) for key in version_fields
        },
    }


def _wait_for_terminal(record, result_path: pathlib.Path,
                       acceptance_path: pathlib.Path, timeout: float) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if (result_path.is_file() and result_path.stat().st_size > 0 and
                acceptance_path.is_file() and acceptance_path.stat().st_size > 0):
            return
        record.refresh()
        if not record.running:
            raise RuntimeError(
                f"adapter exited {record.exit_code} before terminal artifacts")
        time.sleep(0.1)
    raise TimeoutError("task timed out before terminal artifacts")


def _wait_for_ros_graph(environment: Mapping[str, str], record,
                        timeout: float, required_nodes) -> None:
    import subprocess
    deadline = time.monotonic() + timeout
    env = os.environ.copy()
    env.update(environment)
    while time.monotonic() < deadline:
        record.refresh()
        if not record.running:
            raise RuntimeError(
                f"adapter exited {record.exit_code} before ROS graph readiness")
        try:
            result = subprocess.run(
                ("rosnode", "list"), env=env, stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL, text=True, timeout=2.0, check=False)
            nodes = [line for line in result.stdout.splitlines() if line.strip()]
            if result.returncode == 0 and graph_ready(nodes, required_nodes):
                return
        except (OSError, subprocess.TimeoutExpired):
            pass
        time.sleep(0.25)
    raise TimeoutError("frozen stack did not reach ROS graph readiness")


def _append_log(path: pathlib.Path, message: str) -> None:
    with path.open("a", encoding="utf-8") as stream:
        stream.write(f"{time.time():.6f} {message}\n")


def _source_hashes(repo_root: pathlib.Path):
    hashes = {}
    for relative in TASK_AWARE_SOURCE_ROOTS:
        path = repo_root / relative
        hashes[relative] = source_tree_hash(path) if path.is_dir() else None
    return hashes


def _write_inputs(trial_dir: pathlib.Path, validated: ValidatedTrial) -> None:
    (trial_dir / "scenario.yaml").write_text(
        yaml.safe_dump(validated.scenario.data, sort_keys=True), encoding="utf-8")
    (trial_dir / "baseline.yaml").write_text(
        yaml.safe_dump(validated.baselines.data, sort_keys=True), encoding="utf-8")


def run_trial(config: TrialConfig,
              adapter: Optional[FrozenAdapter] = None) -> TrialOutcome:
    # Validation and repository identity precede all trial-directory side effects.
    validated = validate_trial(config, adapter=adapter)
    if config.mode == "benchmark" and not validated.repository["clean"]:
        raise RuntimeError(
            "paper-grade benchmark refuses a dirty repository: " +
            ", ".join(validated.repository["dirty_paths"]))

    trial_dir = prepare_trial_directory(pathlib.Path(config.trial_dir))
    journal = LifecycleJournal(trial_dir / "lifecycle.jsonl")
    runner_log = trial_dir / "runner.log"
    supervisor = ProcessSupervisor()
    port_bundle = None
    isolation_environment = {}
    adapter_spec = None
    fixed_port_preflight = []
    fixed_port_postflight = []
    fixed_port_release_wait = {
        "complete": False, "elapsed": 0.0,
        "probe_count": 0, "ports": [],
    }
    snapshots = {"complete": False, "reason": "not_captured"}
    teardown = {"clean": False, "processes": []}
    raw_result = {}
    acceptance = {"passed": False}
    failure_reason = None
    infrastructure_complete = False
    runtime_scenario_binding = {"complete": False, "reason": "not_validated"}
    provenance_audit = {"complete": False, "reason": "not_validated"}
    adapter_process_snapshot = []

    journal.transition("VALIDATED", "strict scenario and baseline schemas accepted")
    _write_inputs(trial_dir, validated)
    journal.transition("PREPARED", "canonical inputs copied")
    environment = os.environ.copy()
    environment.update({
        "ROS_HOME": str(trial_dir / "ros-home"),
        "ROS_LOG_DIR": str(trial_dir / "ros-log"),
        "S1_TRIAL_ID": validated.scenario.data["id"],
    })
    if config.mode == "benchmark":
        # ROS Noetic's Python entry points use /usr/bin/env.  A parent Conda
        # environment can otherwise select an ABI-incompatible interpreter.
        environment["PATH"] = (
            "/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:"
            "/usr/sbin:/usr/bin:/sbin:/bin")
        inherited_python_path = environment.get("PYTHONPATH", "")
        environment["PYTHONPATH"] = ":".join(filter(None, (
            "/opt/ros/noetic/lib/python3/dist-packages",
            inherited_python_path)))
    pathlib.Path(environment["ROS_HOME"]).mkdir()
    pathlib.Path(environment["ROS_LOG_DIR"]).mkdir()
    environment_record = environment_identity(environment)

    try:
        if config.mode == "benchmark":
            port_bundle = allocate_port_bundle()
            isolation_environment = port_bundle.environment()
            environment.update(isolation_environment)
            environment_record = environment_identity(environment)
            journal.transition("STARTING_MASTER", "starting private ROS master")
            supervisor.start(
                "roscore", ("roscore", "-p", str(port_bundle.ros_master)),
                trial_dir / "roscore.log", environment=environment,
                cwd=config.repo_root)
            _wait_for_tcp(port_bundle.ros_master, config.startup_timeout)
            journal.transition("STARTING_STACK", "private ROS master ready")
        else:
            isolation_environment = {
                key: environment.get(key) for key in
                ("ROS_MASTER_URI", "GAZEBO_MASTER_URI")}
            journal.transition(
                "STARTING_STACK", "development mode reuses external runtime")
            environment_record = environment_identity(environment)

        adapter_spec = validated.adapter.build_command(
            pathlib.Path(config.repo_root), trial_dir, config.gui)
        if config.mode == "benchmark":
            fixed_port_preflight = _audit_fixed_ports(
                adapter_spec.runtime_identity.get("fixed_network_ports", []))
            unavailable = [item for item in fixed_port_preflight
                           if not item["available"]]
            if unavailable:
                raise RuntimeError(
                    "frozen PX4/MAVROS network ports are already in use: " +
                    ", ".join(f"{item['protocol']}:{item['port']}"
                              for item in unavailable))
        adapter_record = supervisor.start(
            adapter_spec.name, adapter_spec.command,
            trial_dir / "adapter.log", environment=environment,
            cwd=config.repo_root)
        _append_log(runner_log, f"started adapter pid={adapter_record.pid}")
        if config.capture_runtime:
            _wait_for_ros_graph(
                environment, adapter_record, config.startup_timeout,
                validated.adapter.required_nodes)
            adapter_process_snapshot = adapter_record.process_group_snapshot()
        elif not adapter_record.running:
            raise RuntimeError(
                f"adapter exited {adapter_record.exit_code} during startup")
        journal.transition("READY", "frozen stack readiness accepted")
        snapshots = collect_runtime_snapshots(
            trial_dir, environment, enabled=config.capture_runtime)
        journal.transition("RUNNING", "terminal contract armed")
        contract = validated.adapter.terminal_contract()
        result_path = trial_dir / contract.result_path
        acceptance_path = trial_dir / contract.acceptance_path
        timeout = min(config.task_timeout, adapter_spec.task_timeout)
        _wait_for_terminal(adapter_record, result_path, acceptance_path, timeout)
        raw_result = _read_json(result_path)
        aerial_map = extract_aerial_map_metrics(trial_dir / "raw/m5-audit.json")
        if aerial_map is not None:
            raw_result = dict(raw_result)
            raw_result["aerial_map"] = aerial_map
        acceptance = _read_json(acceptance_path)
        runtime_scenario_binding = dict(
            validated.adapter.validate_runtime_evidence(
                validated.scenario.data, trial_dir))
        if adapter_spec.runtime_identity.get("source_roots"):
            raw_provenance = _read_json(trial_dir / "raw/provenance.json")
            provenance_audit = validate_provenance_bundle(
                validated.scenario.data["id"],
                adapter_spec.runtime_identity, raw_provenance,
                environment_record, isolation_environment,
                adapter_process_snapshot)
        else:
            provenance_audit = {
                "complete": True,
                "kind": "test_or_undefined_dynamic_adapter",
            }
        journal.transition("TERMINAL", "terminal artifacts received")
        journal.transition("COLLECTING", "normalizing frozen evidence")
        # Allow the frozen wrapper to finish its own acceptance script cleanly.
        deadline = time.monotonic() + 20.0
        while adapter_record.running and time.monotonic() < deadline:
            time.sleep(0.1)
        adapter_record.refresh()
        adapter_exited_before_teardown = not adapter_record.running
        journal.transition("TEARDOWN", "bounded process-group teardown")
        teardown = supervisor.teardown()
        owned_ports_clear = (port_bundle is None or
                             all(not _port_open(port)
                                 for port in port_bundle.all_ports))
        teardown["owned_ports_clear"] = owned_ports_clear
        fixed_port_release_wait = wait_for_port_release(
            adapter_spec.runtime_identity.get("fixed_network_ports", []))
        fixed_port_postflight = fixed_port_release_wait["ports"]
        teardown["fixed_port_release_wait"] = fixed_port_release_wait
        teardown["fixed_network_ports_clear"] = (
            fixed_port_release_wait["complete"])
        infrastructure_complete = bool(
            raw_result.get("infrastructure_complete") is True and
            runtime_scenario_binding.get("complete") is True and
            provenance_audit.get("complete") is True and
            adapter_exited_before_teardown and
            adapter_record.exit_code in contract.complete_exit_codes and
            teardown["clean"] and
            owned_ports_clear and teardown["fixed_network_ports_clear"])
        if not infrastructure_complete:
            failure_reason = "terminal evidence or teardown was incomplete"
        journal.transition("VERIFIED", "process and port teardown audited")
        journal.transition("COMPLETE", "single trial finalized")
    except Exception as exc:
        failure_reason = f"{type(exc).__name__}: {exc}"
        _append_log(runner_log, failure_reason)
        try:
            journal.fail(failure_reason)
        except Exception:
            pass
        if journal.state == "FAILED":
            journal.transition("TEARDOWN", "mandatory cleanup after failure")
        teardown = supervisor.teardown()
        if port_bundle is not None:
            teardown["owned_ports_clear"] = all(
                not _port_open(port) for port in port_bundle.all_ports)
        else:
            teardown["owned_ports_clear"] = True
        if adapter_spec is not None:
            fixed_port_release_wait = wait_for_port_release(
                adapter_spec.runtime_identity.get("fixed_network_ports", []))
            fixed_port_postflight = fixed_port_release_wait["ports"]
        else:
            fixed_port_release_wait = wait_for_port_release(())
        teardown["fixed_port_release_wait"] = fixed_port_release_wait
        teardown["fixed_network_ports_clear"] = (
            fixed_port_release_wait["complete"])

    metrics = normalize_task_aware(
        raw_result, acceptance,
        {"complete": infrastructure_complete, "reason": failure_reason})
    write_json(trial_dir / "metrics.json", metrics)
    environment_record.update({
        "mode": config.mode,
        "ports": port_bundle.as_dict() if port_bundle else None,
        "isolation_environment": isolation_environment,
    })
    write_json(trial_dir / "environment.json", environment_record)
    grade = grade_execution(
        mode=config.mode,
        new_master=config.mode == "benchmark",
        owned_processes=config.mode == "benchmark",
        clean_teardown=(teardown.get("clean") is True and
                        teardown.get("owned_ports_clear") is True and
                        teardown.get("fixed_network_ports_clear") is True),
        snapshots_complete=snapshots.get("complete") is True,
        repo_clean=validated.repository["clean"] is True,
        infrastructure_complete=infrastructure_complete,
        terminal_contract_passed=acceptance.get("passed") is True,
        provenance_complete=provenance_audit.get("complete") is True)
    manifest_base = {
        "schema_version": 1,
        "trial_id": validated.scenario.data["id"],
        "method": validated.adapter.method,
        "adapter": validated.adapter.adapter_name,
        "candidate_policy": validated.adapter.candidate_policy,
        "dynamic_demo_validated": validated.adapter.dynamic_demo_validated,
        "mode": config.mode,
        "inputs": {
            "scenario_sha256": validated.scenario.sha256,
            "baseline_sha256": validated.baselines.sha256,
        },
        "repository": dict(validated.repository),
        "frozen_source_hashes": _source_hashes(pathlib.Path(config.repo_root)),
        "exact_command": list(adapter_spec.command) if adapter_spec else None,
        "adapter_runtime_identity": (
            dict(adapter_spec.runtime_identity) if adapter_spec else None),
        "isolation": {
            "new_ros_master": config.mode == "benchmark",
            "full_process_ownership": config.mode == "benchmark",
            "gazebo_reset_used": False,
            "ros_master_reused": config.mode == "development",
            "environment": isolation_environment,
            "fixed_network_port_preflight": fixed_port_preflight,
            "fixed_network_port_postflight": fixed_port_postflight,
        },
        "snapshots": snapshots,
        "runtime_scenario_binding": runtime_scenario_binding,
        "provenance_audit": provenance_audit,
        "processes": teardown.get("processes", []),
        "adapter_process_snapshot": adapter_process_snapshot,
        "teardown": teardown,
        "metrics": metrics,
        "execution_grade": grade,
        "failure_reason": failure_reason,
        "lifecycle_terminal_state": journal.state,
    }
    manifest = seal_manifest(trial_dir, manifest_base)
    exit_code = 0 if infrastructure_complete else 2
    return TrialOutcome(manifest=manifest, exit_code=exit_code)


def build_argument_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True, type=pathlib.Path)
    parser.add_argument("--baselines", required=True, type=pathlib.Path)
    parser.add_argument("--trial-dir", required=True, type=pathlib.Path)
    parser.add_argument(
        "--artifact-root", type=pathlib.Path,
        help="external root for large artifacts; requires relative --trial-dir")
    parser.add_argument("--mode", choices=("benchmark", "development"),
                        default="benchmark")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--validate-only", action="store_true")
    parser.add_argument("--repo-root", type=pathlib.Path)
    return parser


def main(argv=None):
    arguments = build_argument_parser().parse_args(argv)
    repo_root = (arguments.repo_root or
                 pathlib.Path(__file__).resolve().parents[4])
    trial_dir = resolve_trial_directory(
        arguments.trial_dir, arguments.artifact_root)
    config = TrialConfig(
        scenario_path=arguments.scenario,
        baseline_path=arguments.baselines,
        trial_dir=trial_dir,
        repo_root=repo_root,
        mode=arguments.mode,
        gui=arguments.gui)
    try:
        validated = validate_trial(config)
        if arguments.validate_only:
            print(json.dumps({
                "valid": True,
                "scenario_id": validated.scenario.data["id"],
                "method": validated.adapter.method,
                "adapter": validated.adapter.adapter_name,
                "scenario_sha256": validated.scenario.sha256,
                "baseline_sha256": validated.baselines.sha256,
                "trial_directory_created": False,
            }, indent=2, sort_keys=True))
            return 0
        outcome = run_trial(config)
        print(json.dumps({
            "trial_dir": str(trial_dir),
            "trial_status": outcome.manifest["metrics"]["trial_status"],
            "paper_grade": outcome.manifest["execution_grade"]["paper_grade"],
            "manifest": str(trial_dir / "manifest.json"),
        }, indent=2, sort_keys=True))
        return outcome.exit_code
    except Exception as exc:
        print(f"benchmark validation/startup failed: {type(exc).__name__}: {exc}",
              file=sys.stderr)
        return 2
