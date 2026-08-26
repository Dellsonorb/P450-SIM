import hashlib
import json
import os
import pathlib
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
sys.path.insert(0, str(REPO / "Modules" / "aerial_ground_bridge" / "src"))

from aerial_ground_bridge.ground_overlay import (  # noqa: E402
    load_overlay_config,
    verify_ground_repository,
)


GROUND_AUTHORITY = pathlib.Path(os.environ.get(
    "P450_GROUND_AUTHORITY", str(REPO / ".external" / "ground-authority")))
GROUND_AUTHORITY_COMMIT = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_FEATURE_COMMIT = "f452de316a11abd9259ce1139b37d7edc1625e31"


class M32StabilizationContractTest(unittest.TestCase):
    def test_overlay_pins_clean_ground_feature_and_preserves_authority(self):
        config = load_overlay_config(str(
            PACKAGE / "config" / "m32_ground_overlay.yaml"))
        self.assertTrue(config.ground_root.endswith("/.external/ground-m32-source"))
        self.assertEqual(GROUND_FEATURE_COMMIT, config.expected_commit)
        if not pathlib.Path(config.ground_root).is_dir():
            self.skipTest("provide .external/ground-m32-source for verification")
        provenance = verify_ground_repository(config.ground_root, config)
        self.assertTrue(provenance.clean)
        self.assertEqual(GROUND_FEATURE_COMMIT, provenance.commit)

        self.assertEqual(GROUND_AUTHORITY_COMMIT, subprocess.check_output(
            ["git", "-C", str(GROUND_AUTHORITY), "rev-parse", "HEAD"],
            text=True).strip())
        self.assertEqual("", subprocess.check_output(
            ["git", "-C", str(GROUND_AUTHORITY), "status",
             "--porcelain=v1", "--untracked-files=all"], text=True).strip())

    def test_runner_is_targeted_and_never_invokes_the_formal_matrix(self):
        source = (PACKAGE / "scripts" / "run_m32_single.bash").read_text()
        self.assertIn(GROUND_AUTHORITY_COMMIT, source)
        self.assertIn(GROUND_FEATURE_COMMIT, source)
        self.assertIn("m32_ground_overlay.yaml", source)
        self.assertIn("m32_smoke_scenarios.yaml", source)
        self.assertIn("m32_trial.launch", source)
        self.assertIn("verify_m32_overlay.py", source)
        self.assertLess(
            source.index('source "${REPO_ROOT}/devel/setup.bash"'),
            source.index('verify_m32_overlay.py'))
        self.assertIn("status --porcelain=v1 --untracked-files=all", source)
        self.assertIn("timeout --signal=INT --kill-after=20s", source)
        self.assertNotIn("paper_benchmark_matrix", source)
        self.assertNotIn("run_m31_matrix", source)
        self.assertNotIn("docs/results/m31_", source)
        self.assertNotIn("manual_brick_pose", source)

    def test_diagnostics_are_additive_and_capture_stabilization_evidence(self):
        launch = PACKAGE / "launch" / "m32_trial.launch"
        root = ET.parse(str(launch)).getroot()
        text = launch.read_text()
        self.assertEqual(1, text.count("m3_trial.launch"))
        diagnostic = next(node for node in root.findall("node")
                          if node.attrib.get("name") == "m32_diagnostics")
        self.assertEqual("m32_diagnostics.py", diagnostic.attrib["type"])
        source = (PACKAGE / "scripts" / "m32_diagnostics.py").read_text()
        for token in (
                "/m3/benchmark/phase", "/ground_pick/status",
                "/bunker/approach_status", "/ground_pick/refine_status",
                "/brick_rgbd_perception/points",
                "/brick_rgbd_perception/mask",
                "/arm_controller/follow_joint_trajectory/goal",
                "/arm_controller/follow_joint_trajectory/result",
                "/arm_controller/state",
                "/gazebo/model_states", "/gazebo/link_states",
                "brick_model_state", "gripper_link_states",
                "/gazebo/get_model_state", "brick_phase_snapshots",
                "ground_state_snapshots", "target_sweep_rejections",
                "refine_status_history", "refine_cloud_samples",
                "refine_mask_samples", "arm_goal_history",
                "arm_result_history", "arm_tracking_samples"):
            self.assertIn(token, source)

    def test_smoke_set_is_small_and_separate_from_m31(self):
        import yaml
        document = yaml.safe_load((
            PACKAGE / "config" / "m32_smoke_scenarios.yaml").read_text())
        identifiers = [item["id"] for item in document["scenarios"]]
        self.assertEqual(document["expected_count"], len(identifiers))
        self.assertGreaterEqual(len(identifiers), 5)
        self.assertLessEqual(len(identifiers), 6)
        self.assertEqual(len(identifiers), len(set(identifiers)))
        self.assertIn("m32_safe_reject_target_sweep", identifiers)
        self.assertTrue({"o0t0_02_left_yaw20", "o1t0_04_far_yaw40",
                         "o1t0_06_edge_yaw60"}.issubset(identifiers))

    def test_formal_m31_inputs_and_results_remain_byte_identical(self):
        matrix = PACKAGE / "config" / "paper_benchmark_matrix.yaml"
        self.assertEqual(
            "49769161b33866c39f993ca25ce209faf329e71c5052057dc2558bcbdf9d2543",
            hashlib.sha256(matrix.read_bytes()).hexdigest())
        results = PACKAGE / "docs" / "results" / "m31_74b67cfa"
        digest = hashlib.sha256()
        for path in sorted(item for item in results.rglob("*") if item.is_file()):
            digest.update(path.relative_to(results).as_posix().encode())
            digest.update(b"\0")
            digest.update(path.read_bytes())
            digest.update(b"\0")
        # The constant intentionally binds the existing evidence tree; new
        # M3.2 evidence must be written elsewhere.
        self.assertEqual(
            "eee057376431016ad3559e0c8564cf73e4041064cf1158065c0dfa553fcc014f",
            digest.hexdigest())

    def test_recorded_stabilization_smoke_is_complete_and_fail_closed(self):
        root = PACKAGE / "docs" / "results" / "m32_ff1135ce"
        index = json.loads((root / "evidence-index.json").read_text())
        self.assertTrue(index["evidence_complete"])
        self.assertEqual(6, len(index["manifests"]))
        positives = []
        rejection = None
        for name, expected_hash in sorted(index["manifests"].items()):
            trial = root / "trials" / name
            manifest_path = trial / "manifest.json"
            self.assertEqual(expected_hash, hashlib.sha256(
                manifest_path.read_bytes()).hexdigest())
            manifest = json.loads(manifest_path.read_text())
            self.assertTrue(manifest["evidence_complete"])
            self.assertEqual("ff1135ce97386c408b27d467193666416236492e",
                             manifest["m3_git_head"])
            self.assertEqual(GROUND_FEATURE_COMMIT,
                             manifest["ground_commit"])
            self.assertEqual(GROUND_AUTHORITY_COMMIT,
                             manifest["ground_authority_commit"])
            for artifact, digest in manifest["artifacts"].items():
                self.assertEqual(digest, hashlib.sha256(
                    (trial / artifact).read_bytes()).hexdigest())
            self.assertEqual(manifest["m32_diagnostics_sha256"],
                             hashlib.sha256((trial / "m32-diagnostics.json")
                                            .read_bytes()).hexdigest())
            result = json.loads((trial / "result.json").read_text())
            diagnostics = json.loads(
                (trial / "m32-diagnostics.json").read_text())
            if name == "06_safe_reject":
                rejection = (result, diagnostics)
            else:
                positives.append((result, diagnostics))
        self.assertEqual(5, len(positives))
        for result, diagnostics in positives:
            for field in ("initial_detection_success", "approach_success",
                          "navigation_success", "refine_success",
                          "planning_success", "grasp_success",
                          "end_to_end_success"):
                self.assertTrue(result[field], field)
            self.assertGreaterEqual(result["brick_lift"], 0.10)
            self.assertGreaterEqual(len(diagnostics["arm_result_history"]), 4)
            self.assertTrue(all(item["error_code"] == 0
                                for item in diagnostics["arm_result_history"]))
        result, diagnostics = rejection
        self.assertTrue(result["initial_detection_success"])
        self.assertFalse(result["approach_success"])
        self.assertFalse(result["end_to_end_success"])
        self.assertEqual([0.0, 0.0], result["final_cmd_vel"])
        self.assertTrue(result["traversal_obstacle_audit"]["costmap_observed"])
        self.assertEqual([], diagnostics["arm_goal_history"])
        self.assertIsNone(result["official_pose"])


if __name__ == "__main__":
    unittest.main()
