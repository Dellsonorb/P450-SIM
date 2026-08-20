#!/usr/bin/env python3
"""Bind a successful M2 Step 2 result to its launch provenance/artifacts."""

import argparse
import json
import os
import pathlib
import tempfile

from aerial_ground_bridge.evidence import build_manifest, validate_provenance


def _load(path):
    with pathlib.Path(path).open("r", encoding="utf-8") as stream:
        return json.load(stream)


def _atomic_json(path, payload):
    path = pathlib.Path(path)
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
    arguments = parser.parse_args()
    run_dir = pathlib.Path(arguments.run_dir).resolve()
    provenance = validate_provenance(_load(run_dir / "provenance.json"))
    artifacts = [run_dir / "result.json", run_dir / "runtime.log"]
    screenshot = run_dir / "gazebo.png"
    if screenshot.exists():
        artifacts.append(screenshot)
    manifest = build_manifest(provenance, run_dir / "result.json", artifacts)
    _atomic_json(run_dir / "manifest.json", manifest)
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
