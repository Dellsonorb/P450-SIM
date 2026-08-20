"""Fail-closed provenance and artifact binding for the M2 Step 2 smoke."""

import hashlib
import json
import pathlib


class EvidenceError(RuntimeError):
    pass


REQUIRED_PROVENANCE_FIELDS = {
    "m2_git_head", "m2_package_tree", "m2_worktree_clean",
    "ground_git_head", "ground_source_sha256", "ground_worktree_clean",
    "overlay_manifest_sha256", "ros_distro", "gazebo_debian_version",
    "ubuntu_release", "launch_command",
}


def _hex(value, length, field):
    if (not isinstance(value, str) or len(value) != length or
            any(character not in "0123456789abcdef" for character in value)):
        raise EvidenceError("{} must be {} lowercase hexadecimal characters".format(
            field, length))


def validate_provenance(payload):
    if not isinstance(payload, dict) or set(payload) != REQUIRED_PROVENANCE_FIELDS:
        raise EvidenceError("provenance fields are incomplete or unexpected")
    _hex(payload["m2_git_head"], 40, "m2_git_head")
    _hex(payload["m2_package_tree"], 40, "m2_package_tree")
    _hex(payload["ground_git_head"], 40, "ground_git_head")
    _hex(payload["ground_source_sha256"], 64, "ground_source_sha256")
    _hex(payload["overlay_manifest_sha256"], 64, "overlay_manifest_sha256")
    if payload["m2_worktree_clean"] is not True:
        raise EvidenceError("M2 worktree was not clean at launch")
    if payload["ground_worktree_clean"] is not True:
        raise EvidenceError("Ground worktree was not clean at launch")
    if payload["ros_distro"] != "noetic":
        raise EvidenceError("smoke did not use ROS Noetic")
    for field in ("gazebo_debian_version", "ubuntu_release", "launch_command"):
        if not isinstance(payload[field], str) or not payload[field]:
            raise EvidenceError("{} must be a non-empty string".format(field))
    return dict(payload)


def sha256_file(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as stream:
        while True:
            block = stream.read(1024 * 1024)
            if not block:
                break
            digest.update(block)
    return digest.hexdigest()


def build_manifest(provenance, result_path, artifact_paths):
    provenance = validate_provenance(provenance)
    result_path = pathlib.Path(result_path)
    try:
        with result_path.open("r", encoding="utf-8") as stream:
            result = json.load(stream)
    except (OSError, ValueError) as error:
        raise EvidenceError("cannot read result: {}".format(error))
    if result.get("success") is not True:
        raise EvidenceError("cannot bind a failed smoke result")
    if result.get("provenance") != provenance:
        raise EvidenceError("result provenance does not match launch provenance")
    artifacts = {}
    for raw_path in artifact_paths:
        path = pathlib.Path(raw_path)
        if not path.is_file():
            raise EvidenceError("artifact is missing: {}".format(path))
        if path.name in artifacts:
            raise EvidenceError("artifact basenames must be unique")
        artifacts[path.name] = {
            "bytes": path.stat().st_size,
            "sha256": sha256_file(path),
        }
    if result_path.name not in artifacts:
        raise EvidenceError("result must be listed as an artifact")
    return {
        "state": "BOUND",
        "acceptance_passed": True,
        "provenance": provenance,
        "source_key": result.get("source_key"),
        "artifacts": artifacts,
    }
