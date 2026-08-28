import importlib.util
import json
import pathlib
import tempfile
import unittest


MODULE_PATH = pathlib.Path(__file__).parents[1] / "verifier/postflight_verifier_v2.py"
SPEC = importlib.util.spec_from_file_location("postflight_verifier_v2", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class RepairedEvidenceContractsTest(unittest.TestCase):
    def _layout(self, root):
        paper = root / "paper"
        repo = paper / "source/repo"
        trial = paper / "artifacts/trial"
        adapter = repo / "run_adapter.bash"
        adapter.parent.mkdir(parents=True)
        adapter.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        adapter.chmod(0o755)
        trial.mkdir(parents=True)
        return paper, repo, trial, adapter

    def _manifest(self, repo, adapter):
        command = [str(adapter), "--gui=false"]
        return {
            "adapter": "task_aware",
            "exact_command": command,
            "adapter_runtime_identity": {
                "root": str(repo), "head": "a" * 40, "clean": True,
            },
            "teardown": {"processes": [{
                "name": "task_aware_frozen_baseline", "command": command,
            }]},
        }

    def test_regular_hashing_excludes_valid_repo_symlink(self):
        with tempfile.TemporaryDirectory() as temp:
            paper, repo, trial, adapter = self._layout(pathlib.Path(temp))
            regular = trial / "result.json"
            regular.write_text("{}\n", encoding="utf-8")
            expected = repo / "Modules/brick_aerial_perception/scripts/node.py"
            expected.parent.mkdir(parents=True)
            expected.write_text("#!/usr/bin/python3\n", encoding="utf-8")
            links = trial / "source-libexec/lib/brick_aerial_perception"
            links.mkdir(parents=True)
            (links / "node.py").symlink_to(expected)
            records = MODULE.collect_regular_artifact_records(trial)
            self.assertEqual(["result.json"], [item["path"] for item in records])
            self.assertTrue(MODULE.audit_symlink_contract(
                trial, paper, repo)["complete"])

    def test_source_libexec_link_must_target_declared_source(self):
        with tempfile.TemporaryDirectory() as temp:
            paper, repo, trial, _ = self._layout(pathlib.Path(temp))
            expected = repo / "Modules/brick_aerial_perception/scripts/node.py"
            wrong = repo / "Modules/brick_aerial_perception/scripts/wrong.py"
            expected.parent.mkdir(parents=True)
            expected.write_text("expected\n", encoding="utf-8")
            wrong.write_text("wrong\n", encoding="utf-8")
            links = trial / "source-libexec/lib/brick_aerial_perception"
            links.mkdir(parents=True)
            (links / "node.py").symlink_to(wrong)
            report = MODULE.audit_symlink_contract(trial, paper, repo)
            self.assertFalse(report["complete"])
            self.assertIn(
                "SOURCE_LIBEXEC_TARGET_MISMATCH:"
                "source-libexec/lib/brick_aerial_perception/node.py",
                report["failures"])

    def test_broken_or_escaping_symlink_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper, repo, trial, _ = self._layout(pathlib.Path(temp))
            (trial / "broken").symlink_to(trial / "missing")
            report = MODULE.audit_symlink_contract(trial, paper, repo)
            self.assertFalse(report["complete"])
            self.assertTrue(any(value.startswith("BROKEN_OR_LOOPING_SYMLINK")
                                for value in report["failures"]))
            (trial / "broken").unlink()
            outside = pathlib.Path(temp) / "outside"
            outside.write_text("outside", encoding="utf-8")
            (trial / "escape").symlink_to(outside)
            report = MODULE.audit_symlink_contract(trial, paper, repo)
            self.assertFalse(report["complete"])
            self.assertTrue(any(value.startswith("SYMLINK_TARGET_ESCAPE")
                                for value in report["failures"]))

    def test_adapter_inside_exact_clean_repo_passes(self):
        with tempfile.TemporaryDirectory() as temp:
            _, repo, _, adapter = self._layout(pathlib.Path(temp))
            report = MODULE.audit_adapter_contract(
                self._manifest(repo, adapter), repo, adapter, "a" * 40)
            self.assertTrue(report["complete"], report)

    def test_adapter_outside_or_via_symlink_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper, repo, _, adapter = self._layout(pathlib.Path(temp))
            outside = paper / "outside.bash"
            outside.write_text("#!/bin/sh\n", encoding="utf-8")
            outside.chmod(0o755)
            manifest = self._manifest(repo, adapter)
            manifest["exact_command"][0] = str(outside)
            manifest["teardown"]["processes"][0]["command"][0] = str(outside)
            report = MODULE.audit_adapter_contract(
                manifest, repo, adapter, "a" * 40)
            self.assertFalse(report["complete"])
            self.assertIn("ADAPTER_COMMAND_NOT_EXPECTED", report["failures"])
            linked = repo / "linked.bash"
            linked.symlink_to(outside)
            manifest["exact_command"][0] = str(linked)
            report = MODULE.audit_adapter_contract(
                manifest, repo, adapter, "a" * 40)
            self.assertFalse(report["complete"])
            self.assertTrue(any(value.startswith("INVALID_EXACT_COMMAND")
                                for value in report["failures"]))

    def test_teardown_command_via_symlink_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            _, repo, _, adapter = self._layout(pathlib.Path(temp))
            linked = repo / "adapter-link.bash"
            linked.symlink_to(adapter)
            manifest = self._manifest(repo, adapter)
            manifest["teardown"]["processes"][0]["command"][0] = str(linked)
            report = MODULE.audit_adapter_contract(
                manifest, repo, adapter, "a" * 40)
            self.assertFalse(report["complete"])
            self.assertTrue(any(value.startswith(
                "INVALID_TEARDOWN_ADAPTER_COMMAND")
                for value in report["failures"]))


if __name__ == "__main__":
    unittest.main()
