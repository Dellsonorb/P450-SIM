import json
import pathlib
import sys
import tempfile
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.evidence import (  # noqa: E402
    EvidenceError,
    build_paper_matrix_manifest,
)


SOURCE = {
    "m3_git_head": "a" * 40,
    "m3_package_tree": "b" * 40,
    "ground_commit": "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
    "ground_source_sha256": "c" * 64,
}


class PaperEvidenceTest(unittest.TestCase):
    def complete_matrix(self, root):
        pairs = []
        for ordinal in range(1, 37):
            strategy = "ground" if ordinal % 2 else "aerial"
            scenario = "paper_{:02d}".format((ordinal + 1) // 2)
            relative = "trials/{:02d}".format(ordinal)
            trial = root / relative
            trial.mkdir(parents=True)
            (trial / "manifest.json").write_text(json.dumps({
                "evidence_complete": True,
                "scenario_id": scenario,
                "strategy": strategy,
            }))
            (trial / "provenance.json").write_text(json.dumps(SOURCE))
            (trial / "result.json").write_text(json.dumps({
                "scenario_id": scenario,
                "strategy": strategy,
                "downstream_source_hash": "same-downstream",
            }))
            pairs.append((scenario, strategy, relative))
        for name in ("paper_benchmark_matrix.yaml", "trials.json",
                     "summary.json", "comparison.csv", "REPORT.md",
                     "matrix.log"):
            (root / name).write_text(name)
        return pairs

    def test_binds_exact_thirty_six_paired_trials_and_paper_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            pairs = self.complete_matrix(root)
            manifest = build_paper_matrix_manifest(root, pairs, SOURCE)
            self.assertTrue(manifest["evidence_complete"])
            self.assertEqual(36, manifest["completion_count"])
            self.assertEqual(18, manifest["scenario_count"])
            self.assertEqual(36, len(manifest["trials"]))
            self.assertIn("paper_benchmark_matrix.yaml",
                          manifest["artifacts"])
            with self.assertRaisesRegex(EvidenceError, "36"):
                build_paper_matrix_manifest(root, pairs[:-1], SOURCE)

    def test_rejects_one_trial_with_wrong_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            pairs = self.complete_matrix(root)
            path = root / pairs[4][2] / "result.json"
            result = json.loads(path.read_text())
            result["scenario_id"] = "different"
            path.write_text(json.dumps(result))
            with self.assertRaisesRegex(EvidenceError, "identity"):
                build_paper_matrix_manifest(root, pairs, SOURCE)


if __name__ == "__main__":
    unittest.main()
