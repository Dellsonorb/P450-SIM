#!/usr/bin/env python3
"""Build/verify Ground Noetic overlay with audited GT-isolation patches."""

import argparse
import hashlib
import json
import os
import pathlib
import shutil
import subprocess
import tempfile

import yaml


SYSTEM_PATH = (
    "/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:"
    "/usr/sbin:/usr/bin:/sbin:/bin"
)
PATCHES = {
    "bunker_aubo_gazebo": (
        "src/guarded_brick_attachment.cpp",
        "guarded_attachment_gt_isolation.patch",
    ),
    "brick_pick_demo": (
        "src/brick_pick_node.cpp",
        "brick_pick_gt_isolation.patch",
    ),
}


def sha256(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def atomic_json(path, payload):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=str(path.parent),
            delete=False) as stream:
        json.dump(payload, stream, indent=2, sort_keys=True)
        stream.write("\n")
        temporary = stream.name
    os.replace(temporary, str(path))


def verify(overlay, patch_root, mobile_plugin):
    manifest_path = overlay / "scientific-isolation-manifest.json"
    if not manifest_path.is_file():
        raise RuntimeError("scientific isolation manifest is missing")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("state") != "BUILT":
        raise RuntimeError("scientific overlay is not BUILT")
    patch_records = manifest.get("patches") or {}
    if set(patch_records) != set(PATCHES):
        raise RuntimeError("scientific patch set is incomplete or unexpected")
    for package, record in patch_records.items():
        target = overlay / "src" / package / record["target"]
        patch = patch_root / record["patch"]
        if sha256(target) != record["active_source_sha256"]:
            raise RuntimeError("active scientific source hash mismatch: " + package)
        if sha256(patch) != record["patch_sha256"]:
            raise RuntimeError("scientific patch hash mismatch: " + package)
    required = (
        overlay / "devel/lib/libguarded_brick_attachment.so",
        overlay / "devel/lib/brick_pick_demo/brick_pick_node",
        overlay / "devel/lib/libm2_bunker_mobile_manipulation_plugin.so",
    )
    if not all(path.is_file() for path in required):
        raise RuntimeError("scientific overlay runtime binary is missing")
    base = json.loads((overlay / "manifest.json").read_text(encoding="utf-8"))
    replacement = base.get("compatibility_replacement") or {}
    if (replacement.get("kind") != "BUNKER_MOBILE_MANIPULATION_GAZEBO11" or
            replacement.get("replacement_sha256") != sha256(mobile_plugin)):
        raise RuntimeError("mobile compatibility source hash mismatch")
    return manifest


def main():
    script = pathlib.Path(__file__).resolve()
    package = script.parents[1]
    repository = script.parents[3]
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--overlay", required=True)
    parser.add_argument("--bunker-mobile-manipulation-plugin", required=True)
    parser.add_argument("--verify-only", action="store_true")
    arguments = parser.parse_args()

    overlay = pathlib.Path(arguments.overlay).resolve()
    patch_root = package / "compat" / "noetic"
    mobile_plugin = pathlib.Path(
        arguments.bunker_mobile_manipulation_plugin).resolve()
    if arguments.verify_only:
        print(json.dumps(
            verify(overlay, patch_root, mobile_plugin), sort_keys=True))
        return 0

    config_path = pathlib.Path(arguments.config).resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    ground_root = (config_path.parent / config["ground_root"]).resolve()
    base_prepare = repository / (
        "Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py")
    command = [
        "python3", str(base_prepare),
        "--config", str(config_path),
        "--overlay", str(overlay),
        "--bunker-mobile-manipulation-plugin",
        str(mobile_plugin),
        "--clean-build",
    ]
    subprocess.run(command, check=True)

    records = {}
    package_paths = {
        item["name"]: item["path"] for item in config["packages"]
    }
    for package_name, (target_relative, patch_name) in PATCHES.items():
        upstream = ground_root / package_paths[package_name]
        destination = overlay / "src" / package_name
        if destination.is_symlink():
            destination.unlink()
        elif destination.exists():
            shutil.rmtree(str(destination))
        shutil.copytree(
            str(upstream), str(destination), symlinks=True,
            ignore=shutil.ignore_patterns(
                "__pycache__", "*.pyc", "*.pyo", "build", "devel"),
        )
        target = destination / target_relative
        patch_file = patch_root / patch_name
        original_hash = sha256(target)
        subprocess.run(
            ["patch", "--batch", "--forward", "--fuzz=0",
             str(target), str(patch_file)], check=True)
        records[package_name] = {
            "target": target_relative,
            "patch": patch_name,
            "upstream_source_sha256": original_hash,
            "patch_sha256": sha256(patch_file),
            "active_source_sha256": sha256(target),
        }

    manifest_path = overlay / "manifest.json"
    base_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    build_command = (
        "export PATH='{}'; unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME "
        "PYTHONPATH CMAKE_PREFIX_PATH CMAKE_MODULE_PATH PKG_CONFIG_PATH "
        "LD_LIBRARY_PATH; source /opt/ros/noetic/setup.bash && "
        "PYTHONDONTWRITEBYTECODE=1 catkin_make -C '{}' "
        "-DCATKIN_ENABLE_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3"
    ).format(SYSTEM_PATH, overlay)
    subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", build_command],
        check=True)
    built_mobile = overlay / "devel/lib/libbunker_planar_drive_plugin.so"
    runtime_mobile = overlay / (
        "devel/lib/libm2_bunker_mobile_manipulation_plugin.so")
    shutil.copy2(str(built_mobile), str(runtime_mobile))
    base_manifest["state"] = "BUILT"
    replacement = base_manifest.get("compatibility_replacement") or {}
    replacement.update({
        "runtime_binary": runtime_mobile.name,
        "runtime_binary_sha256": sha256(runtime_mobile),
    })
    base_manifest["compatibility_replacement"] = replacement
    atomic_json(manifest_path, base_manifest)
    scientific = {
        "schema_version": 1,
        "state": "BUILT",
        "ground_root": str(ground_root),
        "ground_commit": base_manifest["ground_commit"],
        "ground_source_sha256": base_manifest["ground_source_sha256"],
        "authoritative_ground_modified": False,
        "patches": records,
        "build_command": build_command,
    }
    atomic_json(overlay / "scientific-isolation-manifest.json", scientific)
    print(json.dumps(
        verify(overlay, patch_root, mobile_plugin), indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
