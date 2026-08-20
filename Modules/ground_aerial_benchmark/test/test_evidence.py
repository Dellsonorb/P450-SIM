import json
import pathlib
import sys
import tempfile
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.evidence import (  # noqa: E402
    EvidenceError,
    build_matrix_manifest,
    build_trial_manifest,
)


EXPECTED = {
    "strategy": "ground",
    "scenario_id": "easy_01_center_yaw0",
    "scenario_hash": "scene-sha",
    "m3_git_head": "a" * 40,
    "m3_package_tree": "b" * 40,
    "ground_commit": "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
    "ground_source_sha256": "c" * 64,
    "downstream_source_hash": "c" * 64,
}


class TrialEvidenceTest(unittest.TestCase):
    def valid_run(self, root):
        result = {
            "strategy": EXPECTED["strategy"],
            "scenario_id": EXPECTED["scenario_id"],
            "scenario_hash": EXPECTED["scenario_hash"],
            "infrastructure_complete": True,
            "terminal_recorded": True,
            "coarse_publish_count": 1,
        }
        provenance = dict(EXPECTED)
        provenance.update({
            "m3_clean_at_launch": True,
            "ground_clean_at_launch": True,
            "ros_distro": "noetic",
            "ubuntu_release": "20.04",
            "gazebo_version": "11.15.1",
            "moveit_version": "1.1.16",
            "px4_git_head": "d" * 40,
            "launch_command": "roslaunch ground_aerial_benchmark m3_trial.launch",
        })
        (root / "result.json").write_text(json.dumps(result))
        (root / "provenance.json").write_text(json.dumps(provenance))
        (root / "overlay-manifest.json").write_text(json.dumps({
            "state": "BUILT", "ground_commit": EXPECTED["ground_commit"],
            "ground_clean": True,
            "ground_source_sha256": EXPECTED["ground_source_sha256"],
        }))
        for name in ("scenario.yaml", "aerial-scenario.yaml",
                     "viewpoint.yaml", "world.sdf",
                     "traversal-obstacle.sdf", "runtime.log"):
            (root / name).write_text(name)

    def test_binds_complete_terminal_trial_and_all_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.valid_run(root)
            manifest = build_trial_manifest(root, EXPECTED, 0)
            self.assertTrue(manifest["evidence_complete"])
            self.assertEqual(9, len(manifest["artifacts"]))
            self.assertEqual(0, manifest["launch_exit_code"])

    def test_rejects_source_mismatch_missing_artifact_and_unrecorded_terminal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.valid_run(root)
            provenance = json.loads((root / "provenance.json").read_text())
            provenance["m3_git_head"] = "e" * 40
            (root / "provenance.json").write_text(json.dumps(provenance))
            with self.assertRaisesRegex(EvidenceError, "m3_git_head"):
                build_trial_manifest(root, EXPECTED, 0)
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.valid_run(root)
            (root / "world.sdf").unlink()
            with self.assertRaisesRegex(EvidenceError, "world.sdf"):
                build_trial_manifest(root, EXPECTED, 0)
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.valid_run(root)
            result = json.loads((root / "result.json").read_text())
            result["terminal_recorded"] = False
            (root / "result.json").write_text(json.dumps(result))
            with self.assertRaisesRegex(EvidenceError, "terminal"):
                build_trial_manifest(root, EXPECTED, 0)

    def test_scientific_rejection_is_valid_but_infrastructure_failure_is_not(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            self.valid_run(root)
            result = json.loads((root / "result.json").read_text())
            result.update({"initial_detection_success": False,
                           "coarse_publish_count": 0})
            (root / "result.json").write_text(json.dumps(result))
            self.assertTrue(build_trial_manifest(
                root, EXPECTED, 0)["evidence_complete"])
            result["infrastructure_complete"] = False
            (root / "result.json").write_text(json.dumps(result))
            with self.assertRaisesRegex(EvidenceError, "infrastructure"):
                build_trial_manifest(root, EXPECTED, 0)

    def test_matrix_manifest_requires_thirty_identity_bound_trial_manifests(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            source = {key: EXPECTED[key] for key in (
                "m3_git_head", "m3_package_tree", "ground_commit",
                "ground_source_sha256")}
            pairs = []
            for ordinal in range(1, 31):
                strategy = "ground" if ordinal % 2 else "aerial"
                scenario = "scene_{:02d}".format((ordinal + 1) // 2)
                relative = "trials/{:02d}".format(ordinal)
                trial = root / relative
                trial.mkdir(parents=True)
                (trial / "manifest.json").write_text(json.dumps({
                    "evidence_complete": True, "scenario_id": scenario,
                    "strategy": strategy,
                }))
                (trial / "provenance.json").write_text(json.dumps(source))
                (trial / "result.json").write_text(json.dumps({
                    "scenario_id": scenario, "strategy": strategy,
                    "downstream_source_hash": "same-downstream",
                }))
                pairs.append((scenario, strategy, relative))
            for name in ("benchmark_matrix.yaml", "trials.json",
                         "summary.json", "comparison.csv", "REPORT.md",
                         "matrix.log"):
                (root / name).write_text(name)
            manifest = build_matrix_manifest(root, pairs, source)
            self.assertTrue(manifest["evidence_complete"])
            self.assertEqual(30, manifest["completion_count"])
            with self.assertRaisesRegex(EvidenceError, "30"):
                build_matrix_manifest(root, pairs[:-1], source)


if __name__ == "__main__":
    unittest.main()
