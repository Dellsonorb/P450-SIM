"""Prepare a never-reused SSD runtime state for the env-i launcher."""

from __future__ import annotations

import os
import pathlib
import re

from .environment import RuntimeLayout


_RUNTIME_DIRECTORIES = (
    "home", "ros-home", "ros-log", "xdg-cache", "tmp", "gazebo/log",
    "python-cache", "shader-cache/gl", "shader-cache/cuda",
    "shader-cache/mesa", "px4-log", "audit",
)


def sitecustomize_user_site(user_base: pathlib.Path,
                            python_version: str) -> pathlib.Path:
    if not re.fullmatch(r"[0-9]+\.[0-9]+", str(python_version)):
        raise ValueError("python_version must be major.minor")
    return (pathlib.Path(user_base) / "lib" /
            f"python{python_version}" / "site-packages")


def _write_exclusive(path: pathlib.Path, content: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        try:
            path.unlink()
        except FileNotFoundError:
            pass
        raise


def prepare_runtime_state(layout: RuntimeLayout, *, python_version: str):
    """Create the unique state root and install the external startup hook."""
    runtime = layout.runtime_root
    if runtime.exists() or runtime.is_symlink():
        raise FileExistsError(runtime)
    runtime.mkdir(parents=True, mode=0o700)
    for relative in _RUNTIME_DIRECTORIES:
        (runtime / relative).mkdir(parents=True, exist_ok=False)
    user_site = sitecustomize_user_site(
        runtime / "python-user", python_version)
    user_site.mkdir(parents=True, exist_ok=False)
    source = pathlib.Path(__file__).resolve().parents[1] / (
        "sitecustomize/usercustomize.py")
    target = user_site / "usercustomize.py"
    _write_exclusive(target, source.read_bytes())
    return {
        "runtime_root": runtime,
        "python_user_site": user_site,
        "startup_hook": target,
    }
