#!/usr/bin/python3
"""Create one clean runtime root, then exec an env-i equivalent shell."""

import argparse
import os
import pathlib
import sys


TOOLS_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS_ROOT))

from hermetic_runtime.environment import RuntimeLayout, build_base_environment
from hermetic_runtime.launcher import prepare_runtime_state


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--paper-root", required=True, type=pathlib.Path)
    parser.add_argument("--runtime-root", required=True, type=pathlib.Path)
    parser.add_argument("--repo-root", required=True, type=pathlib.Path)
    parser.add_argument("--clean-devel", required=True, type=pathlib.Path)
    parser.add_argument("--px4-root", required=True, type=pathlib.Path)
    arguments, benchmark_args = parser.parse_known_args(argv)
    if benchmark_args and benchmark_args[0] == "--":
        benchmark_args = benchmark_args[1:]
    if not benchmark_args:
        parser.error("benchmark runner arguments are required after --")
    layout = RuntimeLayout(
        paper_root=arguments.paper_root,
        runtime_root=arguments.runtime_root,
        repo_root=arguments.repo_root,
        clean_devel=arguments.clean_devel,
        px4_root=arguments.px4_root)
    prepare_runtime_state(
        layout,
        python_version=f"{sys.version_info.major}.{sys.version_info.minor}")
    environment = build_base_environment(os.environ, layout)
    inner = TOOLS_ROOT / "bin/hermetic_inner.bash"
    command = [
        "/bin/bash", "--noprofile", "--norc", str(inner), "--",
        *benchmark_args,
    ]
    # Passing an entirely constructed map to execve is the programmatic
    # equivalent of env -i; no ambient variable survives implicitly.
    os.chdir(layout.repo_root)
    os.execve("/bin/bash", command, environment)


if __name__ == "__main__":
    raise SystemExit(main())
