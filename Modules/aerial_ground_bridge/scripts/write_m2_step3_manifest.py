#!/usr/bin/env python3
"""Validate and bind one complete M2 Step 3 result to its exact sources."""

import argparse
import json
import os
import pathlib
import subprocess
import tempfile

from aerial_ground_bridge.ground_overlay import (
    hash_selected_sources,
    load_overlay_config,
    verify_ground_repository,
)
from aerial_ground_bridge.step3_evidence import build_step3_manifest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
CONFIG = PACKAGE / "config" / "ground_complete_overlay.yaml"


def _git(root, *arguments):
    return subprocess.check_output(
        ["git", "-C", str(root)] + list(arguments), text=True).strip()


def _atomic_json(path, payload):
    with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=str(path.parent),
            delete=False) as stream:
        json.dump(payload, stream, indent=2, sort_keys=True)
        stream.write("\n")
        temporary = stream.name
    os.replace(temporary, str(path))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--launch-exit-code", required=True, type=int)
    arguments = parser.parse_args()
    run_dir = pathlib.Path(arguments.run_dir).resolve()
    provenance = json.loads((run_dir / "provenance.json").read_text())
    config = load_overlay_config(CONFIG)
    ground = verify_ground_repository(config.ground_root, config)
    current_head = _git(REPO, "rev-parse", "HEAD")
    current_tree = _git(
        REPO, "rev-parse", "HEAD:Modules/aerial_ground_bridge")
    artifact_names = (
        "result.json", "provenance.json", "runtime.log",
        "overlay-build.log", "overlay-manifest.json", "scenario.yaml",
        "viewpoint.yaml", "timeouts.yaml",
    )
    manifest = build_step3_manifest(
        provenance,
        run_dir / "result.json",
        [run_dir / name for name in artifact_names],
        arguments.launch_exit_code,
        current_head,
        current_tree,
        ground.commit,
        ground.clean,
        ground.source_sha256,
    )
    destination = run_dir / "manifest.json"
    _atomic_json(destination, manifest)
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
