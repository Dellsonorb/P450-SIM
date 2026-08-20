#!/usr/bin/env python3
"""Generate and optionally build a Noetic overlay from frozen Ground sources."""

import argparse
import hashlib
import json
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

from aerial_ground_bridge.ground_overlay import (
    GroundOverlayError,
    installed_debian_version,
    load_overlay_config,
    verify_ground_repository,
)


SYSTEM_PATH = "/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
UNIQUE_MOBILE_PLUGIN = "libm2_bunker_mobile_manipulation_plugin.so"


def _ensure_link(link, target):
    target = target.resolve()
    if link.is_symlink():
        if link.resolve() != target:
            raise GroundOverlayError("existing overlay link has wrong target: {}".format(link))
        return
    if link.exists():
        raise GroundOverlayError("overlay entry is not an expected symlink: {}".format(link))
    link.symlink_to(target, target_is_directory=True)


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _install_compatibility_copy(destination, upstream, replacement):
    """Copy one frozen package and replace only its audited Gazebo plugin."""
    if destination.is_symlink():
        destination.unlink()
    elif destination.exists():
        shutil.rmtree(str(destination))
    shutil.copytree(
        str(upstream), str(destination), symlinks=True,
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo", "build", "devel"),
    )
    target = destination / "src" / "bunker_planar_drive_plugin.cpp"
    if not target.is_file():
        raise GroundOverlayError("frozen BUNKER plugin source is missing")
    shutil.copy2(str(replacement), str(target))


def _install_patched_frozen_copy(destination, upstream, patch_file):
    """Copy the verified package and apply one auditable Noetic-only patch."""
    if destination.is_symlink():
        destination.unlink()
    elif destination.exists():
        shutil.rmtree(str(destination))
    shutil.copytree(
        str(upstream), str(destination), symlinks=True,
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo", "build", "devel"),
    )
    target = destination / "src" / "bunker_planar_drive_plugin.cpp"
    if not target.is_file():
        raise GroundOverlayError("frozen BUNKER plugin source is missing")
    subprocess.run(
        ["patch", "--batch", "--forward", str(target), str(patch_file)],
        check=True,
    )


def _atomic_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=str(path.parent), delete=False) as stream:
        json.dump(payload, stream, indent=2, sort_keys=True)
        stream.write("\n")
        temporary = pathlib.Path(stream.name)
    os.replace(str(temporary), str(path))


def main():
    script = pathlib.Path(__file__).resolve()
    repository = script.parents[3]
    package = script.parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config", default=str(package / "config" / "ground_overlay.yaml"))
    parser.add_argument(
        "--overlay", default=str(repository / "build" / "m2_ground_noetic_overlay"))
    parser.add_argument("--build", action="store_true")
    parser.add_argument("--clean-build", action="store_true")
    parser.add_argument("--bunker-mobile-manipulation-plugin")
    parser.add_argument(
        "--use-frozen-ground-mobile-plugin", action="store_true",
        help=("build the verified Ground commit's exact BUNKER plugin source "
              "under the unique Noetic compatibility library name"))
    parser.add_argument(
        "--frozen-ground-mobile-plugin-patch",
        help=("apply one integration-owned patch to the verified Ground "
              "plugin copy; the Ground worktree remains byte-identical"))
    arguments = parser.parse_args()

    plugin_options = sum(bool(item) for item in (
        arguments.bunker_mobile_manipulation_plugin,
        arguments.use_frozen_ground_mobile_plugin,
        arguments.frozen_ground_mobile_plugin_patch,
    ))
    if plugin_options > 1:
        raise GroundOverlayError(
            "mobile plugin replacement options are mutually exclusive")

    config = load_overlay_config(arguments.config)
    ground_root = pathlib.Path(config.ground_root)
    provenance = verify_ground_repository(ground_root, config)
    overlay = pathlib.Path(arguments.overlay).resolve()
    allowed_parent = (repository / "build").resolve()
    try:
        overlay.relative_to(allowed_parent)
    except ValueError:
        raise GroundOverlayError("overlay must remain below repository build directory")
    if arguments.clean_build:
        for generated in (overlay / "build", overlay / "devel"):
            if generated.exists():
                shutil.rmtree(str(generated))
    source = overlay / "src"
    source.mkdir(parents=True, exist_ok=True)
    expected_names = {item.name for item in config.packages}
    unexpected = [item.name for item in source.iterdir()
                  if item.name != "CMakeLists.txt" and item.name not in expected_names]
    if unexpected:
        raise GroundOverlayError("unexpected overlay entries: {}".format(sorted(unexpected)))
    compatibility_replacement = None
    if plugin_options:
        patch_file = None
        if arguments.use_frozen_ground_mobile_plugin:
            replacement = ground_root / (
                "src/bunker_aubo_project/bunker_navigation/src/"
                "bunker_planar_drive_plugin.cpp")
            replacement = replacement.resolve()
            replacement_relative = replacement.relative_to(ground_root.resolve())
            replacement_source = "verified_ground:" + replacement_relative.as_posix()
            replacement_kind = "FROZEN_GROUND_GAZEBO11_EXACT_SOURCE"
        elif arguments.frozen_ground_mobile_plugin_patch:
            replacement = ground_root / (
                "src/bunker_aubo_project/bunker_navigation/src/"
                "bunker_planar_drive_plugin.cpp")
            replacement = replacement.resolve()
            patch_file = pathlib.Path(
                arguments.frozen_ground_mobile_plugin_patch).resolve()
            try:
                patch_relative = patch_file.relative_to(repository.resolve())
            except ValueError:
                raise GroundOverlayError(
                    "compatibility patch must remain in the M2 repository")
            if not patch_file.is_file():
                raise GroundOverlayError("compatibility patch is missing")
            replacement_source = (
                "verified_ground+patch:" + patch_relative.as_posix())
            replacement_kind = "PATCHED_FROZEN_GROUND_GAZEBO11_SOURCE"
        else:
            replacement = pathlib.Path(
                arguments.bunker_mobile_manipulation_plugin).resolve()
            try:
                replacement_relative = replacement.relative_to(repository.resolve())
            except ValueError:
                raise GroundOverlayError(
                    "compatibility replacement must remain in the M2 repository")
            replacement_source = replacement_relative.as_posix()
            replacement_kind = "BUNKER_MOBILE_MANIPULATION_GAZEBO11"
        if not replacement.is_file():
            raise GroundOverlayError("compatibility replacement source is missing")
        if "bunker_navigation" not in expected_names:
            raise GroundOverlayError(
                "compatibility replacement requires bunker_navigation")
        compatibility_replacement = {
            "kind": replacement_kind,
            "source": replacement_source,
            "replacement_sha256": _sha256(replacement),
            "target": "bunker_navigation/src/bunker_planar_drive_plugin.cpp",
        }
        if patch_file is not None:
            compatibility_replacement.update({
                "upstream_sha256": _sha256(replacement),
                "patch_sha256": _sha256(patch_file),
            })

    for item in config.packages:
        upstream = ground_root / item.relative_path
        destination = source / item.name
        if compatibility_replacement and item.name == "bunker_navigation":
            if patch_file is not None:
                _install_patched_frozen_copy(
                    destination, upstream, patch_file)
                compatibility_replacement["replacement_sha256"] = _sha256(
                    destination / "src" / "bunker_planar_drive_plugin.cpp")
            else:
                _install_compatibility_copy(destination, upstream, replacement)
        else:
            _ensure_link(destination, upstream)
    cmake_link = source / "CMakeLists.txt"
    if not cmake_link.exists():
        subprocess.run(
            ["bash", "-lc", "source /opt/ros/noetic/setup.bash && catkin_init_workspace '{}'".format(source)],
            check=True,
        )

    build_command = (
        "export PATH='{}'; "
        "unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME PYTHONPATH "
        "CMAKE_PREFIX_PATH CMAKE_MODULE_PATH PKG_CONFIG_PATH LD_LIBRARY_PATH; "
        "source /opt/ros/noetic/setup.bash && "
        "PYTHONDONTWRITEBYTECODE=1 catkin_make -C '{}' "
        "-DCATKIN_ENABLE_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3"
    ).format(SYSTEM_PATH, overlay)
    manifest = {
        "state": "PREPARED",
        "ground_root": provenance.root,
        "ground_commit": provenance.commit,
        "ground_clean": provenance.clean,
        "ground_source_sha256": provenance.source_sha256,
        "packages": [
            {"name": item.name, "path": item.relative_path}
            for item in config.packages
        ],
        "overlay": str(overlay),
        "ros_distro": os.environ.get("ROS_DISTRO", ""),
        "gazebo_version": installed_debian_version("gazebo11"),
        "build_command": build_command,
        "compatibility_replacement": compatibility_replacement,
    }
    if arguments.build:
        subprocess.run(
            ["/bin/bash", "--noprofile", "--norc", "-c", build_command],
            check=True,
        )
        manifest["state"] = "BUILT"
        if compatibility_replacement:
            built = overlay / "devel" / "lib" / "libbunker_planar_drive_plugin.so"
            runtime = overlay / "devel" / "lib" / UNIQUE_MOBILE_PLUGIN
            if not built.is_file():
                raise GroundOverlayError(
                    "built mobile-manipulation plugin is missing")
            shutil.copy2(str(built), str(runtime))
            compatibility_replacement.update({
                "runtime_binary": UNIQUE_MOBILE_PLUGIN,
                "runtime_binary_sha256": _sha256(runtime),
            })
    manifest_path = overlay / "manifest.json"
    _atomic_json(manifest_path, manifest)
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except GroundOverlayError as error:
        print("GROUND_OVERLAY_REJECTED: {}".format(error), file=sys.stderr)
        raise SystemExit(2)
