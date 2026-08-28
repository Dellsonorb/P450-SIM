#!/usr/bin/python3
"""Seal the exact PX4 and Livox plugin build products."""

from __future__ import annotations

import argparse
import pathlib

from hermetic_runtime.plugin_build import write_plugin_build_manifest


def parser() -> argparse.ArgumentParser:
    value = argparse.ArgumentParser()
    value.add_argument("--paper-root", type=pathlib.Path, required=True)
    value.add_argument("--repo-root", type=pathlib.Path, required=True)
    value.add_argument("--px4-root", type=pathlib.Path, required=True)
    value.add_argument("--px4-plugin-source", type=pathlib.Path, required=True)
    value.add_argument("--clean-workspace", type=pathlib.Path, required=True)
    value.add_argument("--output", type=pathlib.Path, required=True)
    value.add_argument("--compiler", required=True)
    value.add_argument("--px4-command", action="append", required=True)
    value.add_argument("--livox-configure-command", action="append", required=True)
    value.add_argument("--livox-build-command", action="append", required=True)
    value.add_argument("--resumed-current-clean-build", action="store_true")
    return value


def main() -> int:
    args = parser().parse_args()
    write_plugin_build_manifest(
        paper_root=args.paper_root, repo_root=args.repo_root,
        px4_root=args.px4_root, px4_plugin_source=args.px4_plugin_source,
        clean_workspace=args.clean_workspace,
        output_path=args.output, px4_command=args.px4_command,
        livox_configure_command=args.livox_configure_command,
        livox_build_command=args.livox_build_command,
        compiler=args.compiler,
        resumed_current_clean_build=args.resumed_current_clean_build)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
