"""Strict provenance and artifact binding for complete M2 Step 3 runs."""

import hashlib
import json
import pathlib


class Step3EvidenceError(RuntimeError):
    pass


REQUIRED_PROVENANCE_FIELDS = {
    "m2_git_head", "m2_package_tree", "m2_tracked_clean_at_launch",
    "m1_package_tree", "ground_git_head", "ground_source_sha256",
    "ground_clean_at_launch", "overlay_manifest_sha256",
    "scenario_sha256", "viewpoint_sha256", "timeout_config_sha256",
    "px4_git_head", "ros_distro", "gazebo_debian_version",
    "moveit_debian_version", "ubuntu_release", "launch_command",
}
REQUIRED_ARTIFACTS = {
    "result.json", "provenance.json", "runtime.log", "overlay-build.log",
    "overlay-manifest.json", "scenario.yaml", "viewpoint.yaml",
    "timeouts.yaml",
}


def _hex(value, length, field):
    if (not isinstance(value, str) or len(value) != length or
            any(character not in "0123456789abcdef" for character in value)):
        raise Step3EvidenceError(
            "{} must be {} lowercase hex characters".format(field, length))


def sha256_file(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def validate_step3_provenance(payload):
    if not isinstance(payload, dict) or set(payload) != REQUIRED_PROVENANCE_FIELDS:
        raise Step3EvidenceError("provenance fields are incomplete or unexpected")
    for field in (
            "m2_git_head", "m2_package_tree", "m1_package_tree",
            "ground_git_head", "px4_git_head"):
        _hex(payload[field], 40, field)
    for field in (
            "ground_source_sha256", "overlay_manifest_sha256",
            "scenario_sha256", "viewpoint_sha256", "timeout_config_sha256"):
        _hex(payload[field], 64, field)
    if payload["m2_tracked_clean_at_launch"] is not True:
        raise Step3EvidenceError("M2 tracked source was dirty at launch")
    if payload["ground_clean_at_launch"] is not True:
        raise Step3EvidenceError("Ground source was dirty at launch")
    if payload["ros_distro"] != "noetic":
        raise Step3EvidenceError("run did not use ROS Noetic")
    for field in (
            "gazebo_debian_version", "moveit_debian_version",
            "ubuntu_release", "launch_command"):
        if not isinstance(payload[field], str) or not payload[field]:
            raise Step3EvidenceError("{} must be non-empty".format(field))
    return dict(payload)


def build_step3_manifest(
        provenance, result_path, artifact_paths, launch_exit_code,
        current_m2_head, current_package_tree, current_ground_head,
        ground_clean_after, current_ground_source_sha256):
    provenance = validate_step3_provenance(provenance)
    if int(launch_exit_code) != 0:
        raise Step3EvidenceError("complete launch did not exit successfully")
    if current_m2_head != provenance["m2_git_head"]:
        raise Step3EvidenceError("M2 HEAD changed during the run")
    if current_package_tree != provenance["m2_package_tree"]:
        raise Step3EvidenceError("M2 package tree changed during the run")
    if current_ground_head != provenance["ground_git_head"]:
        raise Step3EvidenceError("Ground HEAD changed during the run")
    if ground_clean_after is not True:
        raise Step3EvidenceError("Ground source became dirty during the run")
    if current_ground_source_sha256 != provenance["ground_source_sha256"]:
        raise Step3EvidenceError("Ground selected source changed during the run")

    result_path = pathlib.Path(result_path)
    try:
        result = json.loads(result_path.read_text())
    except (OSError, ValueError) as error:
        raise Step3EvidenceError("cannot read result: {}".format(error))
    if result.get("success") is not True:
        raise Step3EvidenceError("cannot bind a failed complete task")
    if result.get("provenance") != provenance:
        raise Step3EvidenceError("result provenance differs from launch provenance")

    paths = [pathlib.Path(path) for path in artifact_paths]
    names = [path.name for path in paths]
    if len(names) != len(set(names)):
        raise Step3EvidenceError("artifact basenames must be unique")
    if not REQUIRED_ARTIFACTS.issubset(set(names)):
        raise Step3EvidenceError("one or more required artifacts are missing")
    artifacts = {}
    for path in paths:
        if not path.is_file():
            raise Step3EvidenceError("artifact is missing: {}".format(path))
        artifacts[path.name] = {
            "bytes": path.stat().st_size,
            "sha256": sha256_file(path),
        }
    expected_hashes = {
        "overlay-manifest.json": provenance["overlay_manifest_sha256"],
        "scenario.yaml": provenance["scenario_sha256"],
        "viewpoint.yaml": provenance["viewpoint_sha256"],
        "timeouts.yaml": provenance["timeout_config_sha256"],
    }
    for name, expected in expected_hashes.items():
        if artifacts[name]["sha256"] != expected:
            raise Step3EvidenceError("{} hash differs from provenance".format(name))
    return {
        "state": "BOUND",
        "acceptance_passed": True,
        "launch_exit_code": int(launch_exit_code),
        "provenance": provenance,
        "source_key": result.get("source_key"),
        "terminal_state": result.get("terminal_state"),
        "task_duration": result.get("task_duration"),
        "lift_distance": result.get("lift_distance"),
        "artifacts": artifacts,
    }
