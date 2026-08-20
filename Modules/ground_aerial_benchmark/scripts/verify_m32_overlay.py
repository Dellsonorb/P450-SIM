#!/usr/bin/env python3
"""Fail closed when a cached M3.2 overlay does not match its Ground source."""

import argparse
import hashlib
import json
import pathlib

from aerial_ground_bridge.ground_overlay import (
    GroundOverlayError,
    load_overlay_config,
    verify_ground_repository,
)


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--overlay", required=True)
    arguments = parser.parse_args()
    config = load_overlay_config(arguments.config)
    current = verify_ground_repository(config.ground_root, config)
    overlay = pathlib.Path(arguments.overlay)
    manifest_path = overlay / "manifest.json"
    binary = overlay / "devel" / "lib" / \
        "libm2_bunker_mobile_manipulation_plugin.so"
    if not manifest_path.is_file() or not binary.is_file():
        raise GroundOverlayError("M3.2 overlay artifacts are missing")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    replacement = manifest.get("compatibility_replacement") or {}
    expected = {
        "state": "BUILT",
        "ground_root": current.root,
        "ground_commit": current.commit,
        "ground_source_sha256": current.source_sha256,
    }
    for key, value in expected.items():
        if manifest.get(key) != value:
            raise GroundOverlayError(
                "cached M3.2 overlay {} mismatch".format(key))
    if replacement.get("runtime_binary_sha256") != _sha256(binary):
        raise GroundOverlayError("cached M3.2 runtime binary hash mismatch")
    print(json.dumps({
        "state": "VERIFIED", "ground_commit": current.commit,
        "ground_source_sha256": current.source_sha256,
        "runtime_binary_sha256": _sha256(binary),
    }, sort_keys=True))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (GroundOverlayError, OSError, ValueError, json.JSONDecodeError) as error:
        print("M32_OVERLAY_REJECTED: {}".format(error))
        raise SystemExit(2)
