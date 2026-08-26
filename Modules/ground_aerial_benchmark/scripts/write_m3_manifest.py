#!/usr/bin/env python3
"""Validate one M3 trial and write its artifact manifest."""

import argparse
import json
import os
import pathlib
import subprocess
import sys


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
SOURCE = PACKAGE / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

from ground_aerial_benchmark.evidence import (  # noqa: E402
    EvidenceError,
    build_trial_manifest,
)


GROUND = pathlib.Path(os.environ.get(
    "P450_GROUND_AUTHORITY", str(REPO / ".external" / "ground-authority")))


def _git(root, *arguments):
    return subprocess.check_output(
        ["git", "-C", str(root)] + list(arguments), text=True).strip()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--launch-exit-code", type=int, required=True)
    arguments = parser.parse_args()
    root = pathlib.Path(arguments.run_dir).resolve()
    provenance = json.loads((root / "provenance.json").read_text())
    expected = {
        "strategy": provenance["strategy"],
        "scenario_id": provenance["scenario_id"],
        "scenario_hash": provenance["scenario_hash"],
        "m3_git_head": _git(REPO, "rev-parse", "HEAD"),
        "m3_package_tree": _git(
            REPO, "rev-parse", "HEAD:Modules/ground_aerial_benchmark"),
        "ground_commit": _git(GROUND, "rev-parse", "HEAD"),
        "ground_source_sha256": provenance["ground_source_sha256"],
        "downstream_source_hash": provenance["downstream_source_hash"],
    }
    manifest = build_trial_manifest(
        root, expected, arguments.launch_exit_code)
    path = root / "manifest.json"
    path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (EvidenceError, OSError, KeyError, subprocess.CalledProcessError) as error:
        print("M3_EVIDENCE_REJECTED: {}".format(error), file=sys.stderr)
        raise SystemExit(2)
