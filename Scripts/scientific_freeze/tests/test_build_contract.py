import hashlib
import pathlib
import subprocess
import tempfile
import unittest

from hermetic_runtime.build_contract import (
    BuildContractError,
    validate_build_layout,
    validate_build_manifest,
)
from hermetic_runtime.plugin_build import _source_identity


class BuildLayoutTest(unittest.TestCase):
    def test_all_mutable_and_source_roots_must_resolve_below_paper_root(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            paper.mkdir()
            repo = paper / "source/repo"
            px4 = paper / "workspaces/px4"
            workspace = paper / "workspaces/clean"
            for path in (repo, px4, workspace):
                path.mkdir(parents=True)
            validate_build_layout(paper, repo, px4, workspace)
            with self.assertRaises(BuildContractError):
                validate_build_layout(
                    paper, pathlib.Path("/home/lu/legacy/repo"), px4,
                    workspace)

    def test_symlinked_source_or_workspace_is_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            real_repo = paper / "real-repo"
            px4 = paper / "px4"
            workspace = paper / "workspace"
            for path in (real_repo, px4, workspace):
                path.mkdir(parents=True)
            linked_repo = paper / "repo"
            linked_repo.symlink_to(real_repo, target_is_directory=True)
            with self.assertRaises(BuildContractError):
                validate_build_layout(paper, linked_repo, px4, workspace)


class BuildManifestTest(unittest.TestCase):
    def _valid_product(self, paper, output):
        return {
            "library": output.name,
            "source_path": str(paper / "source/repo/package"),
            "source_sha": "a" * 64,
            "source_tree_git_sha": "b" * 40,
            "build_target": "example_target",
            "compiler": "/usr/bin/c++ (Ubuntu 9.4.0)",
            "command": ["/usr/bin/cmake", "--build", str(paper / "build")],
            "output_path": str(output),
            "output_sha256": hashlib.sha256(output.read_bytes()).hexdigest(),
        }

    def test_complete_inside_paper_regular_output_passes(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            output = paper / "devel/lib/libexample.so"
            output.parent.mkdir(parents=True)
            output.write_bytes(b"ELF fixture")
            source = paper / "source/repo/package"
            source.mkdir(parents=True)
            manifest = {
                "schema_version": 1,
                "status": "COMPLETE",
                "products": [self._valid_product(paper, output)],
            }
            report = validate_build_manifest(manifest, paper)
            self.assertTrue(report["complete"], report)

    def test_missing_provenance_field_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            output = paper / "devel/lib/libexample.so"
            output.parent.mkdir(parents=True)
            output.write_bytes(b"ELF fixture")
            (paper / "source/repo/package").mkdir(parents=True)
            product = self._valid_product(paper, output)
            del product["compiler"]
            report = validate_build_manifest(
                {"schema_version": 1, "status": "COMPLETE",
                 "products": [product]}, paper)
            self.assertFalse(report["complete"])
            self.assertIn("MISSING_FIELD:compiler", report["failures"])

    def test_output_symlink_or_hash_mismatch_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            real = paper / "devel/lib/libreal.so"
            real.parent.mkdir(parents=True)
            real.write_bytes(b"ELF fixture")
            (paper / "source/repo/package").mkdir(parents=True)
            linked = paper / "devel/lib/libexample.so"
            linked.symlink_to(real.name)
            product = self._valid_product(paper, real)
            product["output_path"] = str(linked)
            report = validate_build_manifest(
                {"schema_version": 1, "status": "COMPLETE",
                 "products": [product]}, paper)
            self.assertFalse(report["complete"])
            self.assertIn("OUTPUT_IS_SYMLINK", report["failures"])

            product["output_path"] = str(real)
            product["output_sha256"] = "0" * 64
            report = validate_build_manifest(
                {"schema_version": 1, "status": "COMPLETE",
                 "products": [product]}, paper)
            self.assertFalse(report["complete"])
            self.assertIn("OUTPUT_SHA256_MISMATCH", report["failures"])

    def test_historical_command_or_output_path_fails_closed(self):
        with tempfile.TemporaryDirectory() as temp:
            paper = pathlib.Path(temp) / "paper"
            output = paper / "devel/lib/libexample.so"
            output.parent.mkdir(parents=True)
            output.write_bytes(b"ELF fixture")
            (paper / "source/repo/package").mkdir(parents=True)
            product = self._valid_product(paper, output)
            product["command"].append("/home/lu/navCarProject_ws/devel")
            report = validate_build_manifest(
                {"schema_version": 1, "status": "COMPLETE",
                 "products": [product]}, paper,
                forbidden_roots=(pathlib.Path("/home/lu/navCarProject_ws"),))
            self.assertFalse(report["complete"])
            self.assertIn("FORBIDDEN_PATH_HIT", report["failures"])

    def test_git_source_identity_accepts_repository_root(self):
        with tempfile.TemporaryDirectory() as temp:
            repo = pathlib.Path(temp) / "repo"
            repo.mkdir()
            subprocess.check_call(["/usr/bin/git", "-C", str(repo), "init", "-q"])
            (repo / "input.txt").write_text("tracked\n", encoding="utf-8")
            subprocess.check_call(["/usr/bin/git", "-C", str(repo), "add", "input.txt"])
            subprocess.check_call([
                "/usr/bin/git", "-C", str(repo), "-c", "user.name=Test",
                "-c", "user.email=test@example.invalid", "commit", "-qm",
                "fixture",
            ])
            identity = _source_identity(repo, repo)
            self.assertEqual(40, len(identity["source_tree_git_sha"]))
            self.assertEqual(40, len(identity["source_git_object"]))
            self.assertEqual(64, len(identity["source_sha"]))


if __name__ == "__main__":
    unittest.main()
