#!/usr/bin/env python3

import json
import pathlib
import tempfile
import unittest

from aerial_ground_bridge.evidence import (
    EvidenceError,
    build_manifest,
    validate_provenance,
)


class Step2EvidenceTest(unittest.TestCase):
    def provenance(self):
        return {
            "m2_git_head": "a" * 40,
            "m2_package_tree": "b" * 40,
            "m2_worktree_clean": True,
            "ground_git_head": "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
            "ground_source_sha256": "c" * 64,
            "ground_worktree_clean": True,
            "overlay_manifest_sha256": "d" * 64,
            "ros_distro": "noetic",
            "gazebo_debian_version": "11.15.1",
            "ubuntu_release": "20.04",
            "launch_command": "roslaunch aerial_ground_bridge m2_step2_smoke.launch",
        }

    def test_provenance_requires_clean_exact_authorities(self):
        provenance = self.provenance()
        self.assertEqual(provenance, validate_provenance(provenance))
        for field, value in (
                ("m2_worktree_clean", False),
                ("ground_worktree_clean", False),
                ("ros_distro", "melodic")):
            invalid = dict(provenance)
            invalid[field] = value
            with self.subTest(field=field), self.assertRaises(EvidenceError):
                validate_provenance(invalid)

    def test_manifest_binds_successful_result_and_artifact_hashes(self):
        provenance = self.provenance()
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            result = root / "result.json"
            log = root / "runtime.log"
            result.write_text(json.dumps({
                "success": True, "provenance": provenance,
            }))
            log.write_text("runtime")
            manifest = build_manifest(provenance, result, [result, log])
            self.assertTrue(manifest["acceptance_passed"])
            self.assertEqual({"result.json", "runtime.log"},
                             set(manifest["artifacts"]))
            self.assertEqual(64, len(manifest["artifacts"]["result.json"]["sha256"]))

    def test_manifest_rejects_failed_or_mismatched_result(self):
        provenance = self.provenance()
        with tempfile.TemporaryDirectory() as directory:
            result = pathlib.Path(directory) / "result.json"
            result.write_text(json.dumps({"success": False, "provenance": provenance}))
            with self.assertRaises(EvidenceError):
                build_manifest(provenance, result, [result])
            result.write_text(json.dumps({"success": True, "provenance": {}}))
            with self.assertRaises(EvidenceError):
                build_manifest(provenance, result, [result])


if __name__ == "__main__":
    unittest.main()
