#!/usr/bin/env python3

import json
import hashlib
import pathlib
import tempfile
import unittest

from aerial_ground_bridge.step3_evidence import (
    Step3EvidenceError,
    build_step3_manifest,
    validate_step3_provenance,
)


HEAD = "1" * 40
TREE = "2" * 40
GROUND_HEAD = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_HASH = "3" * 64


def provenance():
    return {
        "m2_git_head": HEAD,
        "m2_package_tree": TREE,
        "m2_tracked_clean_at_launch": True,
        "m1_package_tree": "4" * 40,
        "ground_git_head": GROUND_HEAD,
        "ground_source_sha256": GROUND_HASH,
        "ground_clean_at_launch": True,
        "overlay_manifest_sha256": "5" * 64,
        "scenario_sha256": "6" * 64,
        "viewpoint_sha256": "7" * 64,
        "timeout_config_sha256": "8" * 64,
        "px4_git_head": "9" * 40,
        "ros_distro": "noetic",
        "gazebo_debian_version": "11.15.1-1~focal",
        "moveit_debian_version": "1.1.16-1focal",
        "ubuntu_release": "20.04",
        "launch_command": "roslaunch aerial_ground_bridge m2_step3_shared_world.launch",
    }


def write_artifacts(root, prov):
    paths = {}
    for name in (
            "runtime.log", "overlay-build.log", "overlay-manifest.json",
            "scenario.yaml", "viewpoint.yaml", "timeouts.yaml"):
        path = root / name
        path.write_text(name)
        paths[name] = path
    for field, name in (
            ("overlay_manifest_sha256", "overlay-manifest.json"),
            ("scenario_sha256", "scenario.yaml"),
            ("viewpoint_sha256", "viewpoint.yaml"),
            ("timeout_config_sha256", "timeouts.yaml")):
        prov[field] = hashlib.sha256(paths[name].read_bytes()).hexdigest()
    provenance_path = root / "provenance.json"
    provenance_path.write_text(json.dumps(prov))
    paths[provenance_path.name] = provenance_path
    return list(paths.values())


class Step3EvidenceTest(unittest.TestCase):
    def test_provenance_requires_exact_clean_authorities_and_versions(self):
        self.assertEqual(provenance(), validate_step3_provenance(provenance()))
        for field, value in (
                ("m2_git_head", "bad"),
                ("ground_source_sha256", "bad"),
                ("m2_tracked_clean_at_launch", False),
                ("ground_clean_at_launch", False),
                ("ros_distro", "melodic"),
                ("launch_command", "")):
            payload = provenance()
            payload[field] = value
            with self.subTest(field=field), self.assertRaises(Step3EvidenceError):
                validate_step3_provenance(payload)

    def test_manifest_binds_success_to_current_source_ground_and_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            prov = provenance()
            artifacts = write_artifacts(root, prov)
            result_path = root / "result.json"
            result_path.write_text(json.dumps({"success": True,
                                               "provenance": prov,
                                               "source_key": {"seq": 1}}))
            artifacts.append(result_path)
            manifest = build_step3_manifest(
                prov, result_path, artifacts, launch_exit_code=0,
                current_m2_head=HEAD, current_package_tree=TREE,
                current_ground_head=GROUND_HEAD, ground_clean_after=True,
                current_ground_source_sha256=GROUND_HASH)
            self.assertEqual("BOUND", manifest["state"])
            self.assertTrue(manifest["acceptance_passed"])
            self.assertEqual(set(path.name for path in artifacts),
                             set(manifest["artifacts"]))

    def test_manifest_rejects_failed_exit_stale_source_or_missing_artifact(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            prov = provenance()
            required = write_artifacts(root, prov)
            result_path = root / "result.json"
            result_path.write_text(json.dumps({"success": True,
                                               "provenance": prov}))
            artifacts = [result_path] + required
            common = dict(
                current_m2_head=HEAD, current_package_tree=TREE,
                current_ground_head=GROUND_HEAD, ground_clean_after=True,
                current_ground_source_sha256=GROUND_HASH)
            with self.assertRaises(Step3EvidenceError):
                build_step3_manifest(prov, result_path, artifacts, 1, **common)
            with self.assertRaises(Step3EvidenceError):
                build_step3_manifest(
                    prov, result_path, artifacts, 0,
                    **dict(common, current_m2_head="a" * 40))
            with self.assertRaises(Step3EvidenceError):
                build_step3_manifest(prov, result_path, artifacts[:-1], 0,
                                     **common)


if __name__ == "__main__":
    unittest.main()
