"""Create reproducible provenance for the two approved plugin builds."""

from __future__ import annotations

import hashlib
import pathlib
import subprocess
from typing import Any, Dict, Iterable, List

from .atomic import atomic_write_json
from .build_contract import validate_build_manifest


PX4_PRODUCTS = (
    ("libgazebo_gps_plugin.so", "gazebo_gps_plugin"),
    ("libgazebo_multirotor_base_plugin.so", "gazebo_multirotor_base_plugin"),
    ("libgazebo_motor_model.so", "gazebo_motor_model"),
    ("libgazebo_groundtruth_plugin.so", "gazebo_groundtruth_plugin"),
    ("libgazebo_magnetometer_plugin.so", "gazebo_magnetometer_plugin"),
    ("libgazebo_barometer_plugin.so", "gazebo_barometer_plugin"),
    ("libgazebo_mavlink_interface.so", "gazebo_mavlink_interface"),
    ("libgazebo_imu_plugin.so", "gazebo_imu_plugin"),
)


def _run(command: Iterable[str]) -> str:
    return subprocess.check_output(
        list(command), text=True, stderr=subprocess.STDOUT).strip()


def _sha256(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _source_identity(git_root: pathlib.Path,
                     source_path: pathlib.Path) -> Dict[str, str]:
    head = _run(("/usr/bin/git", "-C", str(git_root), "rev-parse", "HEAD"))
    relative = source_path.resolve(strict=True).relative_to(
        git_root.resolve(strict=True))
    tree_spec = "HEAD^{tree}" if relative == pathlib.Path(".") else (
        f"HEAD:{relative.as_posix()}")
    tree = _run((
        "/usr/bin/git", "-C", str(git_root), "rev-parse",
        tree_spec,
    ))
    return {"source_tree_git_sha": head, "source_sha": hashlib.sha256(
        tree.encode("ascii")).hexdigest(), "source_git_object": tree}


def _product(library: str, target: str, source_path: pathlib.Path,
             git_root: pathlib.Path, output_path: pathlib.Path,
             compiler: str, command: List[str]) -> Dict[str, Any]:
    output = output_path.resolve(strict=True)
    if output_path.is_symlink():
        raise ValueError(f"plugin output is a symlink: {output_path}")
    identity = _source_identity(git_root, source_path)
    return {
        "library": library,
        "source_path": str(source_path.resolve(strict=True)),
        **identity,
        "build_target": target,
        "compiler": compiler,
        "command": list(command),
        "output_path": str(output),
        "output_sha256": _sha256(output),
        "output_bytes": output.stat().st_size,
    }


def write_plugin_build_manifest(
        *, paper_root: pathlib.Path, repo_root: pathlib.Path,
        px4_root: pathlib.Path, px4_plugin_source: pathlib.Path,
        clean_workspace: pathlib.Path,
        output_path: pathlib.Path, px4_command: List[str],
        livox_configure_command: List[str], livox_build_command: List[str],
        compiler: str, resumed_current_clean_build: bool = False) -> Dict[str, Any]:
    px4_source = pathlib.Path(px4_plugin_source)
    px4_output = px4_root / "build/amovlab_sitl_default/build_gazebo"
    livox_source = repo_root / "Simulator/livox_laser_gazebo_plugins"
    products = [
        _product(library, target, px4_source, px4_source,
                 px4_output / library, compiler, px4_command)
        for library, target in PX4_PRODUCTS
    ]
    products.append(_product(
        "liblivox_laser_gazebo_plugins.so",
        "livox_laser_gazebo_plugins", livox_source, repo_root,
        clean_workspace / "devel/lib/liblivox_laser_gazebo_plugins.so",
        compiler, livox_configure_command + ["&&"] + livox_build_command))
    manifest = {
        "schema_version": 1,
        "status": "COMPLETE",
        "paper_root": str(paper_root.resolve(strict=True)),
        "repo_root": str(repo_root.resolve(strict=True)),
        "px4_root": str(px4_root.resolve(strict=True)),
        "px4_plugin_source": str(px4_source.resolve(strict=True)),
        "clean_workspace": str(clean_workspace.resolve(strict=True)),
        "resumed_current_clean_build": bool(resumed_current_clean_build),
        "products": products,
    }
    validation = validate_build_manifest(
        manifest, paper_root,
        forbidden_roots=(
            pathlib.Path("/home/lu/navCarProject_ws"),
            pathlib.Path("/home/lu/P450"),
            pathlib.Path("/home/lu/Prometheus"),
        ))
    manifest["validation"] = validation
    if not validation["complete"]:
        raise ValueError(f"invalid plugin build manifest: {validation}")
    atomic_write_json(output_path, manifest, overwrite=False)
    return manifest
