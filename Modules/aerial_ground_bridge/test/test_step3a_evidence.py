#!/usr/bin/env python3

import json
import pathlib
import tempfile
import unittest

from aerial_ground_bridge.step3a_evidence import (
    EXPECTED_GROUND_COMMIT,
    EXPECTED_PACKAGES,
    Step3AEvidenceError,
    build_step3a_manifest,
)


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


def passing_result():
    return {
        "success": True,
        "rgb_frames": 5,
        "depth_frames": 5,
        "camera_info_valid": True,
        "observation_reached": True,
        "controllers_ready": True,
        "official_pose_count": 1,
        "official_pose_frame": "aubo_i5_base_link",
        "official_pose_valid": True,
        "refine_success": True,
        "planning_success": True,
        "grasp_success": True,
        "manipulation_success": True,
        "physical_lift_success": True,
        "lift_distance": 0.14,
        "static_base_safe": True,
        "forbidden_nodes": [],
    }


def provenance(overlay_sha):
    return {
        "m2_git_head": "a" * 40,
        "m2_package_tree": "b" * 40,
        "m2_tracked_worktree_clean": True,
        "m2_source_unchanged_after": True,
        "ground_git_head": EXPECTED_GROUND_COMMIT,
        "ground_source_sha256": "c" * 64,
        "ground_clean_before": True,
        "ground_clean_after": True,
        "overlay_manifest_sha256": overlay_sha,
        "ros_distro": "noetic",
        "gazebo_debian_version": "11.15.1-1~focal",
        "moveit_debian_version": "1.1.16-1focal",
        "ubuntu_release": "20.04",
        "launch_command": "roslaunch aerial_ground_bridge m2_step3a_static_smoke.launch",
    }


def overlay_document():
    return {
        "state": "BUILT",
        "ground_commit": EXPECTED_GROUND_COMMIT,
        "ground_clean": True,
        "ground_source_sha256": "c" * 64,
        "gazebo_version": "11.15.1-1~focal",
        "ros_distro": "noetic",
        "packages": [
            {"name": name, "path": "src/{}".format(name)}
            for name in sorted(EXPECTED_PACKAGES)
        ],
    }


class Step3AEvidenceTest(unittest.TestCase):
    def prepare(self, root):
        result_path = root / "result.json"
        log_path = root / "runtime.log"
        overlay_path = root / "overlay.json"
        build_log_path = root / "overlay-build.log"
        result_path.write_text(json.dumps(passing_result()))
        log_path.write_text("runtime evidence\n")
        overlay_path.write_text(json.dumps(overlay_document()))
        build_log_path.write_text("fresh overlay build\n")
        return result_path, log_path, overlay_path, build_log_path

    def write_provenance(self, root, payload):
        (root / "provenance.json").write_text(json.dumps(payload))

    def test_manifest_binds_success_result_overlay_and_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            result_path, log_path, overlay_path, _ = self.prepare(root)
            from aerial_ground_bridge.evidence import sha256_file
            valid = provenance(sha256_file(overlay_path))
            self.write_provenance(root, valid)
            manifest = build_step3a_manifest(
                valid,
                result_path, log_path, overlay_path, launch_exit_code=0)
            self.assertTrue(manifest["accepted"])
            self.assertEqual(EXPECTED_GROUND_COMMIT,
                             manifest["ground"]["commit"])
            self.assertEqual(EXPECTED_PACKAGES,
                             set(manifest["overlay"]["packages"]))
            self.assertEqual(64, len(
                manifest["artifacts"]["result.json"]["sha256"]))
            self.assertEqual({
                "result.json", "runtime.log", "provenance.json",
                "overlay-build.log", "overlay_manifest.json",
            }, set(manifest["artifacts"]))

    def test_failed_result_nonzero_exit_and_wrong_overlay_fail_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            result_path, log_path, overlay_path, _ = self.prepare(root)
            from aerial_ground_bridge.evidence import sha256_file
            valid_provenance = provenance(sha256_file(overlay_path))
            self.write_provenance(root, valid_provenance)
            for exit_code in (1, 124):
                with self.assertRaises(Step3AEvidenceError):
                    build_step3a_manifest(
                        valid_provenance, result_path, log_path,
                        overlay_path, exit_code)
            failed = passing_result()
            failed["success"] = False
            result_path.write_text(json.dumps(failed))
            with self.assertRaises(Step3AEvidenceError):
                build_step3a_manifest(
                    valid_provenance, result_path, log_path, overlay_path, 0)

            result_path.write_text(json.dumps(passing_result()))
            bad_overlay = overlay_document()
            bad_overlay["state"] = "PREPARED"
            overlay_path.write_text(json.dumps(bad_overlay))
            invalid = provenance(sha256_file(overlay_path))
            self.write_provenance(root, invalid)
            with self.assertRaises(Step3AEvidenceError):
                build_step3a_manifest(
                    invalid, result_path,
                    log_path, overlay_path, 0)

    def test_provenance_mismatch_or_missing_artifact_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            result_path, log_path, overlay_path, build_log_path = self.prepare(root)
            from aerial_ground_bridge.evidence import sha256_file
            valid = provenance(sha256_file(overlay_path))
            self.write_provenance(root, valid)
            for field, value in (
                    ("m2_tracked_worktree_clean", False),
                    ("m2_source_unchanged_after", False),
                    ("ground_clean_before", False),
                    ("ground_clean_after", False),
                    ("ground_git_head", "d" * 40),
                    ("ros_distro", "melodic"),
                    ("overlay_manifest_sha256", "e" * 64)):
                broken = dict(valid)
                broken[field] = value
                self.write_provenance(root, broken)
                with self.subTest(field=field), self.assertRaises(
                        Step3AEvidenceError):
                    build_step3a_manifest(
                        broken, result_path, log_path, overlay_path, 0)
            self.write_provenance(root, valid)
            build_log_path.unlink()
            with self.assertRaises(Step3AEvidenceError):
                build_step3a_manifest(
                    valid, result_path, log_path, overlay_path, 0)

    def test_runner_writer_and_install_contract_are_bounded_and_isolated(self):
        runner = (PACKAGE / "scripts" / "run_m2_step3a_smoke.bash").read_text()
        writer = (PACKAGE / "scripts" / "write_m2_step3a_manifest.py").read_text()
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        for token in (
                "ground_manipulation_overlay.yaml",
                "m2_ground_manipulation_noetic_overlay",
                "--clean-build",
                "--build",
                "timeout --signal=INT --kill-after=20s",
                "m2_step3a_static_smoke.launch",
                "status --porcelain=v1 --untracked-files=all",
                "write_m2_step3a_manifest.py",
        ):
            self.assertIn(token, runner)
        for forbidden in (
                "prometheus_px4",
                "m2_step2_smoke.launch",
                "one_shot_relay",
                "move_base",
        ):
            self.assertNotIn(forbidden, runner)
        self.assertIn("build_step3a_manifest", writer)
        self.assertIn("scripts/run_m2_step3a_smoke.bash", cmake)
        self.assertIn("scripts/write_m2_step3a_manifest.py", cmake)


if __name__ == "__main__":
    unittest.main()
