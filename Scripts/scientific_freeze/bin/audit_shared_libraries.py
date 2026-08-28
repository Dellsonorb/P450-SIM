#!/usr/bin/python3
"""Audit every REQUIRED plugin in a sealed runtime plugin contract."""

from __future__ import annotations

import argparse
import pathlib

from hermetic_runtime.elf_audit import audit_required_contract


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--contract", type=pathlib.Path, required=True)
    parser.add_argument("--paper-root", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--forbidden-root", type=pathlib.Path,
                        action="append", default=[])
    args = parser.parse_args()
    result = audit_required_contract(
        args.contract, args.paper_root, args.output,
        forbidden_roots=args.forbidden_root)
    return 0 if result["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
