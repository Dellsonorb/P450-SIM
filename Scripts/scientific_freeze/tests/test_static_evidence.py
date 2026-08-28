import hashlib
import json
import pathlib
import tempfile
import unittest

from hermetic_runtime.static_evidence import (
    audit_artifact_lock,
    absolute_sha256sum_tree_digest,
    parse_unittest_log,
)


class StaticEvidenceTests(unittest.TestCase):
    def test_artifact_lock_reports_match_and_drift(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            (root / "locked.txt").write_text("locked\n", encoding="utf-8")
            digest = hashlib.sha256(
                (root / "locked.txt").read_bytes()).hexdigest()
            manifest = root / "lock.json"
            manifest.write_text(json.dumps({
                "files": {"locked.txt": digest},
            }), encoding="utf-8")
            report = audit_artifact_lock(root, manifest)
            self.assertTrue(report["complete"])
            self.assertEqual(report["matched_file_count"], 1)
            (root / "locked.txt").write_text("drift\n", encoding="utf-8")
            report = audit_artifact_lock(root, manifest)
            self.assertFalse(report["complete"])
            self.assertEqual(report["mismatched"], ["locked.txt"])

    def test_absolute_tree_digest_is_content_and_absolute_name_bound(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            (root / "a").write_bytes(b"a")
            (root / "b").write_bytes(b"b")
            (root / "link").symlink_to(root / "a")
            report = absolute_sha256sum_tree_digest(root)
            expected_lines = b"".join(
                hashlib.sha256(path.read_bytes()).hexdigest().encode() +
                b"  " + str(path).encode() + b"\n"
                for path in sorted((root / "a", root / "b")))
            self.assertEqual(
                report["digest_sha256"],
                hashlib.sha256(expected_lines).hexdigest())
            self.assertEqual(report["regular_file_count"], 2)

    def test_unittest_log_sums_groups_and_fails_closed(self):
        report = parse_unittest_log(
            "Ran 2 tests in 0.1s\n\nOK\n"
            "Ran 3 tests in 0.1s\n\nOK (skipped=1)\n")
        self.assertTrue(report["complete"])
        self.assertEqual(report["passed"], 5)
        failed = parse_unittest_log(
            "Ran 2 tests in 0.1s\n\nFAILED (failures=1)\n")
        self.assertFalse(failed["complete"])
        self.assertEqual(failed["failed"], 1)


if __name__ == "__main__":
    unittest.main()
