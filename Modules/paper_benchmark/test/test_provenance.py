#!/usr/bin/env python3
import hashlib
import inspect
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

from paper_benchmark.provenance import (
    capture_command,
    collect_runtime_snapshots,
    git_identity,
    seal_manifest,
    source_tree_hash,
    verify_sha256sums,
    environment_identity,
)


class ProvenanceTest(unittest.TestCase):
    def test_environment_identity_accepts_actual_child_environment(self):
        self.assertIn("environment", inspect.signature(
            environment_identity).parameters)
        identity = environment_identity({
            "ROS_MASTER_URI": "http://127.0.0.1:40123",
            "GAZEBO_MASTER_URI": "http://127.0.0.1:40124",
            "ROS_HOME": "/tmp/trial/ros-home",
            "ROS_LOG_DIR": "/tmp/trial/ros-log",
            "PATH": "/opt/ros/noetic/bin:/usr/bin",
            "PYTHONPATH": "/opt/ros/noetic/lib/python3/dist-packages",
        })
        self.assertEqual(identity["ros_master_uri"],
                         "http://127.0.0.1:40123")
        self.assertEqual(identity["gazebo_master_uri"],
                         "http://127.0.0.1:40124")
        self.assertEqual(identity["child_environment"]["ROS_HOME"],
                         "/tmp/trial/ros-home")
    def test_source_hash_is_stable_and_ignores_generated_results(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            (root / "source.py").write_text("value = 1\n")
            first = source_tree_hash(root)
            (root / "__pycache__").mkdir()
            (root / "__pycache__/source.pyc").write_bytes(b"generated")
            (root / "docs/results/run").mkdir(parents=True)
            (root / "docs/results/run/result.json").write_text("{}")
            self.assertEqual(first, source_tree_hash(root))
            (root / "source.py").write_text("value = 2\n")
            self.assertNotEqual(first, source_tree_hash(root))

    def test_git_identity_records_dirty_paths(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            subprocess.run(["git", "-C", str(root), "config", "user.email",
                            "test@example.com"], check=True)
            subprocess.run(["git", "-C", str(root), "config", "user.name",
                            "Test"], check=True)
            (root / "tracked.txt").write_text("one\n")
            subprocess.run(["git", "-C", str(root), "add", "tracked.txt"], check=True)
            subprocess.run(["git", "-C", str(root), "commit", "-qm", "initial"],
                           check=True)
            clean = git_identity(root)
            self.assertTrue(clean["clean"])
            (root / "tracked.txt").write_text("two\n")
            (root / "untracked.txt").write_text("new\n")
            dirty = git_identity(root)
            self.assertFalse(dirty["clean"])
            self.assertIn("tracked.txt", dirty["dirty_paths"])
            self.assertIn("untracked.txt", dirty["dirty_paths"])

    def test_bounded_capture_writes_success_and_error_records(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            success = capture_command(
                (sys.executable, "-c", "print('ready')"),
                root / "success.json", timeout=1.0)
            self.assertTrue(success["complete"])
            self.assertEqual(success["output"].strip(), "ready")
            failure = capture_command(
                (sys.executable, "-c", "import time; time.sleep(2)"),
                root / "timeout.json", timeout=0.05)
            self.assertFalse(failure["complete"])
            self.assertTrue(failure["timed_out"])
            self.assertEqual(json.loads((root / "timeout.json").read_text()), failure)

    def test_manifest_and_sha256sums_bind_all_retained_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            (root / "raw").mkdir()
            (root / "raw/result.json").write_text('{"success": true}\n')
            (root / "metrics.json").write_text('{"trial_status": "SUCCESS"}\n')
            manifest = seal_manifest(root, {
                "schema_version": 1,
                "execution_grade": {"paper_grade": False,
                                    "non_paper_grade": True,
                                    "reasons": ["development_mode"]},
            })
            indexed = {row["path"] for row in manifest["artifacts"]}
            self.assertEqual(indexed, {"metrics.json", "raw/result.json"})
            self.assertTrue((root / "manifest.json").is_file())
            self.assertTrue((root / "SHA256SUMS").is_file())
            self.assertEqual(verify_sha256sums(root), [])
            checksum_paths = {
                line.split("  ", 1)[1]
                for line in (root / "SHA256SUMS").read_text().splitlines()}
            self.assertEqual(checksum_paths,
                             {"manifest.json", "metrics.json", "raw/result.json"})

    def test_tampering_is_detected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            (root / "data.txt").write_text("original")
            seal_manifest(root, {"schema_version": 1})
            (root / "data.txt").write_text("tampered")
            self.assertEqual(verify_sha256sums(root), ["data.txt"])

    def test_runtime_snapshot_files_record_success_or_explicit_skip(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            skipped = collect_runtime_snapshots(root, {}, enabled=False)
            self.assertFalse(skipped["complete"])
            for name in ("rosgraph.txt", "tf.yaml", "parameters.yaml"):
                self.assertIn("capture_skipped", (root / name).read_text())


if __name__ == "__main__":
    unittest.main()
