"""Explicit environment construction for the external paper launcher."""

from __future__ import annotations

import pathlib
from dataclasses import dataclass
from typing import Mapping


SYSTEM_PATH = (
    "/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:"
    "/usr/sbin:/usr/bin:/sbin:/bin"
)
_SESSION_KEYS = (
    "USER", "LOGNAME", "LANG", "LC_ALL", "LC_CTYPE", "DISPLAY",
    "XAUTHORITY", "DBUS_SESSION_BUS_ADDRESS", "XDG_RUNTIME_DIR",
)


@dataclass(frozen=True)
class RuntimeLayout:
    paper_root: pathlib.Path
    runtime_root: pathlib.Path
    repo_root: pathlib.Path
    clean_devel: pathlib.Path
    px4_root: pathlib.Path

    def __post_init__(self) -> None:
        for field_name in (
                "paper_root", "runtime_root", "repo_root", "clean_devel",
                "px4_root"):
            raw_value = pathlib.Path(getattr(self, field_name))
            if not raw_value.is_absolute():
                raise ValueError(f"{field_name} must be absolute")
            value = raw_value.resolve()
            object.__setattr__(self, field_name, value)
        try:
            self.runtime_root.relative_to(self.paper_root)
            self.repo_root.relative_to(self.paper_root)
            self.clean_devel.relative_to(self.paper_root)
            self.px4_root.relative_to(self.paper_root)
        except ValueError as exc:
            raise ValueError("all runtime inputs must be under paper_root") from exc

    def mutable(self, relative: str) -> str:
        return str(self.runtime_root / relative)


def build_base_environment(host_environment: Mapping[str, str],
                           layout: RuntimeLayout):
    """Build an env-i equivalent map; never copy ambient ROS/Conda paths."""
    environment = {
        key: str(host_environment[key]) for key in _SESSION_KEYS
        if host_environment.get(key)
    }
    user_name = str(host_environment.get("USER") or "")
    real_home = pathlib.Path("/home") / user_name if user_name else pathlib.Path(
        "/__missing_user_home__")
    environment.update({
        "PATH": SYSTEM_PATH,
        "SHELL": "/bin/bash",
        "HOME": layout.mutable("home"),
        "ROS_HOME": layout.mutable("ros-home"),
        "ROS_LOG_DIR": layout.mutable("ros-log"),
        "XDG_CACHE_HOME": layout.mutable("xdg-cache"),
        "TMPDIR": layout.mutable("tmp"),
        "TEMP": layout.mutable("tmp"),
        "TMP": layout.mutable("tmp"),
        "GAZEBO_LOG_PATH": layout.mutable("gazebo/log"),
        "PYTHONUSERBASE": layout.mutable("python-user"),
        "PYTHONPYCACHEPREFIX": layout.mutable("python-cache"),
        "__GL_SHADER_DISK_CACHE_PATH": layout.mutable("shader-cache/gl"),
        "CUDA_CACHE_PATH": layout.mutable("shader-cache/cuda"),
        "MESA_SHADER_CACHE_DIR": layout.mutable("shader-cache/mesa"),
        "PX4_LOG_DIR": layout.mutable("px4-log"),
        "GAZEBO_PLUGIN_PATH": "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
        "GAZEBO_MODEL_PATH": "/usr/share/gazebo-11/models",
        "GAZEBO_RESOURCE_PATH": "/usr/share/gazebo-11",
        "GAZEBO_MODEL_DATABASE_URI": "http://127.0.0.1:9",
        "PYTHONDONTWRITEBYTECODE": "1",
        "P450_FROZEN_RUNTIME_ROOT": str(layout.repo_root),
        "P450_PROMETHEUS_ROOT": str(layout.repo_root),
        "P450_SENSOR_OVERLAY_ROOT": str(layout.repo_root),
        "P450_SENSOR_OVERLAY_DEVEL": str(layout.clean_devel),
        "P450_PX4_ROOT": str(layout.px4_root),
        "P450_GROUND_AUTHORITY": str(layout.repo_root / "Ground"),
        "P450_GROUND_NOETIC_SOURCE": str(layout.repo_root / "Ground"),
        "P450_LEGACY_MODULES": str(layout.repo_root / "Modules"),
        "P450_INTERLOCK_TARGET": str(
            layout.clean_devel / "lib/aerial_ground_bridge/"
            "shared_world_preflight_gate.py"),
        "P450_INTERLOCK_SENTINEL": layout.mutable(
            "audit/interlock-stopped.json"),
        "P450_INTERLOCK_RELEASE_TOKEN": layout.mutable(
            "audit/interlock-release.json"),
        "P450_INTERLOCK_RESUME_ACK": layout.mutable(
            "audit/interlock-resume.json"),
        "P450_RUNTIME_AUDIT_PATH": layout.mutable(
            "audit/runtime-environment.json"),
        "P450_ENVIRONMENT_PREFLIGHT": layout.mutable(
            "audit/environment-preflight.json"),
        "P450_HERMETIC_PAPER_ROOT": str(layout.paper_root),
        "P450_HERMETIC_RUNTIME_ROOT": str(layout.runtime_root),
        "P450_HERMETIC_REPO_ROOT": str(layout.repo_root),
        "P450_HERMETIC_CLEAN_DEVEL": str(layout.clean_devel),
        "P450_HERMETIC_TOOLS_ROOT": str(
            pathlib.Path(__file__).resolve().parents[1]),
        "P450_HERMETIC_FORBIDDEN_ROOTS": str(real_home),
    })
    return environment
