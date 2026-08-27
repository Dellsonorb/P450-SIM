#!/usr/bin/env python3
"""Audit and render the active paper-runtime ground-truth inventory."""

import argparse
import json
import pathlib
import sys

from paper_benchmark.gt_policy import (
    audit_consumers,
    load_inventory,
    render_markdown,
)


def parse_args():
    parser = argparse.ArgumentParser()
    package = pathlib.Path(__file__).resolve().parents[1]
    parser.add_argument(
        "--repo-root", type=pathlib.Path, default=package.parents[1])
    parser.add_argument(
        "--inventory", type=pathlib.Path,
        default=package / "config" / "gt_consumers.yaml")
    parser.add_argument("--json-output", type=pathlib.Path)
    parser.add_argument("--markdown-output", type=pathlib.Path)
    return parser.parse_args()


def _write(path, text):
    if path is None:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def main():
    args = parse_args()
    inventory = load_inventory(args.inventory)
    report = audit_consumers(args.repo_root, inventory)
    _write(args.json_output, json.dumps(
        report, indent=2, sort_keys=True) + "\n")
    markdown = render_markdown(inventory, report)
    _write(args.markdown_output, markdown)
    if args.markdown_output is None:
        sys.stdout.write(markdown)
    failed = bool(
        report["active_forbidden_count"] or
        report["unclassified_matches"] or
        report["missing_declared_matches"])
    return 2 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
