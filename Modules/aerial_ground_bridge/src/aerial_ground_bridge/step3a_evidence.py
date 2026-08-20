"""Fail-closed evidence binding for the M2 Step 3A static smoke."""

import json
import pathlib

from aerial_ground_bridge.evidence import sha256_file
from aerial_ground_bridge.step3a_metrics import step3a_acceptance_passed


EXPECTED_GROUND_COMMIT = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
EXPECTED_PACKAGES = frozenset((
    "aubo_description",
    "bunker_description",
    "dh_ag95_description",
    "roboticsgroup_gazebo_plugins",
    "bunker_aubo_description",
    "bunker_aubo_gazebo",
    "bunker_aubo_moveit_config",
    "brick_rgbd_perception",
    "brick_visual_pick",
    "brick_pick_demo",
))
REQUIRED_PROVENANCE_FIELDS = frozenset((
    "m2_git_head",
    "m2_package_tree",
    "m2_tracked_worktree_clean",
    "m2_source_unchanged_after",
    "ground_git_head",
    "ground_source_sha256",
    "ground_clean_before",
    "ground_clean_after",
    "overlay_manifest_sha256",
    "ros_distro",
    "gazebo_debian_version",
    "moveit_debian_version",
    "ubuntu_release",
    "launch_command",
))


class Step3AEvidenceError(RuntimeError):
    pass


def _load_json(path, label):
    try:
        with pathlib.Path(path).open("r", encoding="utf-8") as stream:
            payload = json.load(stream)
    except (OSError, ValueError) as error:
        raise Step3AEvidenceError("cannot read {}: {}".format(label, error))
    if not isinstance(payload, dict):
        raise Step3AEvidenceError("{} must contain a JSON object".format(label))
    return payload


def _hex(value, length, field):
    if (not isinstance(value, str) or len(value) != length or
            any(character not in "0123456789abcdef" for character in value)):
        raise Step3AEvidenceError(
            "{} must be {} lowercase hexadecimal characters".format(
                field, length))


def _validate_provenance(payload):
    if (not isinstance(payload, dict) or
            set(payload) != REQUIRED_PROVENANCE_FIELDS):
        raise Step3AEvidenceError("provenance fields are incomplete or unexpected")
    _hex(payload["m2_git_head"], 40, "m2_git_head")
    _hex(payload["m2_package_tree"], 40, "m2_package_tree")
    _hex(payload["ground_git_head"], 40, "ground_git_head")
    _hex(payload["ground_source_sha256"], 64, "ground_source_sha256")
    _hex(payload["overlay_manifest_sha256"], 64,
         "overlay_manifest_sha256")
    if payload["m2_tracked_worktree_clean"] is not True:
        raise Step3AEvidenceError("M2 tracked worktree was dirty at launch")
    if payload["m2_source_unchanged_after"] is not True:
        raise Step3AEvidenceError("M2 source changed while smoke was running")
    if (payload["ground_clean_before"] is not True or
            payload["ground_clean_after"] is not True):
        raise Step3AEvidenceError("Ground was not clean before and after smoke")
    if payload["ground_git_head"] != EXPECTED_GROUND_COMMIT:
        raise Step3AEvidenceError("Ground commit is not the frozen authority")
    if payload["ros_distro"] != "noetic":
        raise Step3AEvidenceError("smoke did not use ROS Noetic")
    for field in (
            "gazebo_debian_version", "moveit_debian_version",
            "ubuntu_release", "launch_command"):
        if not isinstance(payload[field], str) or not payload[field]:
            raise Step3AEvidenceError(
                "{} must be a non-empty string".format(field))
    return dict(payload)


def _artifact(path, label):
    path = pathlib.Path(path)
    if not path.is_file():
        raise Step3AEvidenceError("{} artifact is missing: {}".format(
            label, path))
    return {
        "path": str(path.resolve()),
        "bytes": path.stat().st_size,
        "sha256": sha256_file(path),
    }


def build_step3a_manifest(provenance, result_path, log_path,
                          overlay_manifest_path, launch_exit_code):
    """Validate and bind one successful current-source Step 3A run."""
    provenance = _validate_provenance(provenance)
    run_directory = pathlib.Path(result_path).resolve().parent
    recorded_provenance = _load_json(
        run_directory / "provenance.json", "provenance artifact")
    if recorded_provenance != provenance:
        raise Step3AEvidenceError(
            "provenance artifact does not match validated provenance")
    if int(launch_exit_code) != 0:
        raise Step3AEvidenceError(
            "roslaunch exit code is nonzero: {}".format(launch_exit_code))
    result = _load_json(result_path, "result")
    if result.get("success") is not True:
        raise Step3AEvidenceError("cannot bind a failed Step 3A result")
    if not step3a_acceptance_passed(result, 0.10):
        raise Step3AEvidenceError(
            "result does not satisfy Step 3A acceptance conditions")

    overlay = _load_json(overlay_manifest_path, "overlay manifest")
    if overlay.get("state") != "BUILT":
        raise Step3AEvidenceError("manipulation overlay was not freshly built")
    if overlay.get("ground_commit") != EXPECTED_GROUND_COMMIT:
        raise Step3AEvidenceError("overlay Ground commit does not match authority")
    if overlay.get("ground_clean") is not True:
        raise Step3AEvidenceError("overlay was built from a dirty Ground tree")
    if overlay.get("ground_source_sha256") != provenance["ground_source_sha256"]:
        raise Step3AEvidenceError("Ground selected-source hash mismatch")
    if overlay.get("ros_distro") != "noetic":
        raise Step3AEvidenceError("overlay was not built for ROS Noetic")
    if overlay.get("gazebo_version") != provenance["gazebo_debian_version"]:
        raise Step3AEvidenceError("Gazebo version mismatch")
    packages = overlay.get("packages")
    if not isinstance(packages, list):
        raise Step3AEvidenceError("overlay package list is missing")
    names = []
    for item in packages:
        if (not isinstance(item, dict) or set(item) != {"name", "path"} or
                not isinstance(item["name"], str) or
                not isinstance(item["path"], str) or not item["path"]):
            raise Step3AEvidenceError("overlay package entry is invalid")
        names.append(item["name"])
    if len(names) != len(set(names)) or set(names) != EXPECTED_PACKAGES:
        raise Step3AEvidenceError("overlay package allowlist is not exact")

    artifacts = {
        "result.json": _artifact(result_path, "result"),
        "runtime.log": _artifact(log_path, "runtime log"),
        "provenance.json": _artifact(
            run_directory / "provenance.json", "provenance"),
        "overlay-build.log": _artifact(
            run_directory / "overlay-build.log", "overlay build log"),
        "overlay_manifest.json": _artifact(
            overlay_manifest_path, "overlay manifest"),
    }
    if (artifacts["overlay_manifest.json"]["sha256"] !=
            provenance["overlay_manifest_sha256"]):
        raise Step3AEvidenceError("overlay manifest artifact hash mismatch")

    return {
        "state": "BOUND",
        "accepted": True,
        "source": {
            "git_head": provenance["m2_git_head"],
            "package_tree": provenance["m2_package_tree"],
            "tracked_worktree_clean": provenance[
                "m2_tracked_worktree_clean"],
        },
        "ground": {
            "commit": provenance["ground_git_head"],
            "source_sha256": provenance["ground_source_sha256"],
            "clean_before": provenance["ground_clean_before"],
            "clean_after": provenance["ground_clean_after"],
        },
        "environment": {
            "ros_distro": provenance["ros_distro"],
            "gazebo_debian_version": provenance["gazebo_debian_version"],
            "moveit_debian_version": provenance["moveit_debian_version"],
            "ubuntu_release": provenance["ubuntu_release"],
        },
        "launch": {
            "command": provenance["launch_command"],
            "exit_code": int(launch_exit_code),
        },
        "overlay": {
            "manifest_sha256": provenance["overlay_manifest_sha256"],
            "packages": sorted(names),
        },
        "result_summary": {
            "rgb_frames": result["rgb_frames"],
            "depth_frames": result["depth_frames"],
            "official_pose_count": result["official_pose_count"],
            "lift_distance": result["lift_distance"],
            "static_base_safe": result["static_base_safe"],
        },
        "artifacts": artifacts,
    }
