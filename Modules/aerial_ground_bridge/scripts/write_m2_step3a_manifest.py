#!/usr/bin/env python3
"""Bind one successful Step 3A result to source and overlay provenance."""

import argparse
import json
import os
import pathlib
import tempfile

from aerial_ground_bridge.step3a_evidence import build_step3a_manifest


def _load(path):
    with pathlib.Path(path).open("r", encoding="utf-8") as stream:
        return json.load(stream)


def _atomic_json(path, payload):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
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
    parser.add_argument("--overlay-manifest", required=True)
    parser.add_argument("--launch-exit-code", required=True, type=int)
    arguments = parser.parse_args()
    run_dir = pathlib.Path(arguments.run_dir).resolve()
    manifest = build_step3a_manifest(
        _load(run_dir / "provenance.json"),
        run_dir / "result.json",
        run_dir / "runtime.log",
        pathlib.Path(arguments.overlay_manifest).resolve(),
        arguments.launch_exit_code,
    )
    _atomic_json(run_dir / "manifest.json", manifest)
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
