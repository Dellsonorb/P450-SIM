#!/usr/bin/env python3
"""Fail-closed checks for the public source snapshot."""

import json
import hashlib
import pathlib
import re
import subprocess
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


def tracked_files():
    """Return public snapshot files, excluding ignored local build/dependency state."""
    output = subprocess.check_output(
        ["git", "-C", str(ROOT), "ls-files", "-z"])
    return tuple(
        ROOT / item.decode("utf-8")
        for item in output.split(b"\0") if item
    )


class ReleaseLayoutTest(unittest.TestCase):
    def test_active_runtime_files_do_not_embed_developer_home(self):
        runtime_roots = (ROOT / "Modules", ROOT / "Scripts", ROOT / "Ground" / "docker")
        runtime_parts = {"config", "launch", "scripts", "src", "docker"}
        suffixes = {".bash", ".launch", ".py", ".sh", ".yaml", ".yml", ".xml"}
        violations = []
        for runtime_root in runtime_roots:
            for path in runtime_root.rglob("*"):
                if not path.is_file() or path.suffix not in suffixes:
                    continue
                relative = path.relative_to(ROOT)
                if any(part in {"docs", "results", "test", "tests"}
                       for part in relative.parts):
                    continue
                if not runtime_parts.intersection(relative.parts):
                    continue
                if "/home/lu/" in path.read_text(encoding="utf-8", errors="replace"):
                    violations.append(str(relative))
        self.assertEqual(violations, [])

    def test_required_sources_exist(self):
        required = (
            "Modules/brick_aerial_perception/package.xml",
            "Modules/aerial_ground_bridge/package.xml",
            "Modules/task_aware_approach/package.xml",
            "Modules/aerial_traversability/package.xml",
            "Modules/system_baseline_freeze/package.xml",
            "Modules/baselines/irm_base_placement/package.xml",
            "Ground/src/bunker_aubo_project",
            "Simulator/gazebo_simulator",
            "manifests/source-lock.json",
            "Scripts/verify_environment.py",
            "Scripts/bootstrap_dependencies.sh",
            "Scripts/build_paper_baseline.sh",
            ".github/workflows/ci.yml",
            "docs/ARTIFACT_STORAGE_POLICY.md",
            "docs/PAPER_ARTIFACT.md",
            "docs/PRE_SUBMISSION_REPO_AUDIT.md",
            "THIRD_PARTY_LICENSES.md",
            "manifests/paper-artifact-lock.json",
            "Modules/baselines/irm_base_placement/docs/results/"
            "paper-release-bde7974/summary.json",
            "Modules/paper_benchmark/docs/results/"
            "s1-four-baselines-3de1109/summary.json",
        )
        for relative in required:
            self.assertTrue((ROOT / relative).exists(), relative)

    def test_release_build_sources_ground_before_ground_consumers(self):
        script = (ROOT / "Scripts/build_paper_baseline.sh").read_text()
        overlay_build = script.index("prepare_scientific_ground_overlay.py")
        overlay_source = script.index(
            "system_baseline_ground_noetic_overlay/devel/setup.bash")
        ground_consumer = script.index(
            "ground_aerial_benchmark task_aware_approach")
        irm_consumer = script.index(
            "Modules/baselines/irm_base_placement")
        paper_consumer = script.index(
            'build_space "${REPO_ROOT}/Modules/paper_benchmark"')
        self.assertLess(overlay_build, overlay_source)
        self.assertLess(overlay_source, ground_consumer)
        self.assertLess(overlay_source, irm_consumer)
        self.assertLess(irm_consumer, paper_consumer)

    def test_bootstrap_and_verify_cover_px4_python_toml_dependency(self):
        bootstrap = (ROOT / "Scripts/bootstrap_dependencies.sh").read_text()
        verifier = (ROOT / "Scripts/verify_environment.py").read_text()
        self.assertIn("python3-toml", bootstrap)
        self.assertIn('"toml"', verifier)
        self.assertIn("px4_python_modules", verifier)

    def test_source_lock_has_authoritative_commits(self):
        lock = json.loads((ROOT / "manifests/source-lock.json").read_text())
        self.assertEqual(
            lock["p450"]["commit"],
            "c4ad8f94349cd42c4bd3d7b4ea1151857b17b5f2",
        )
        self.assertEqual(
            lock["ground"]["commit"],
            "e3db0f95b9f827c1862d04555e575f5db3711b41",
        )

    def test_paper_artifact_lock_matches_repository_bytes(self):
        lock = json.loads(
            (ROOT / "manifests/paper-artifact-lock.json").read_text())
        mismatches = []
        for relative, expected in lock["files"].items():
            path = ROOT / relative
            actual = hashlib.sha256(path.read_bytes()).hexdigest()
            if actual != expected:
                mismatches.append((relative, expected, actual))
        self.assertEqual(mismatches, [])

    def test_paper_artifact_lock_covers_frozen_runtime_guard(self):
        locked = set(json.loads(
            (ROOT / "manifests/paper-artifact-lock.json").read_text())["files"])
        required = {
            "Modules/paper_benchmark/scripts/run_internal_baseline.bash",
            "Modules/paper_benchmark/scripts/paper_trial_orchestrator.py",
            "Modules/paper_benchmark/launch/paper_trial.launch",
            "Modules/paper_benchmark/launch/ground_discovery_side_up.launch",
            "Modules/paper_benchmark/launch/multiview_pose_source.launch",
            "Modules/paper_benchmark/launch/pose_only_ground_downstream.launch",
            "Modules/paper_benchmark/launch/aerial_bev_ground_downstream.launch",
            "Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_ground_only.yaml",
            "Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_pose_only_uav.yaml",
            "Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_aerial_bev.yaml",
            "Modules/paper_benchmark/config/scenarios/clear_nominal_side_up_task_aware.yaml",
            "Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash",
            "Modules/task_aware_approach/config/task_aware_approach.yaml",
            "Modules/task_aware_approach/config/m5_task_aware.yaml",
            "Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py",
            "Modules/task_aware_approach/scripts/task_aware_approach_node.py",
        }
        self.assertEqual(required - locked, set())

    def test_paper_artifact_lock_covers_external_rbp_method(self):
        locked = set(json.loads(
            (ROOT / "manifests/paper-artifact-lock.json").read_text())["files"])
        required = {
            "Modules/baselines/irm_base_placement/config/aubo_i5_side_up_rbp.json",
            "Modules/baselines/irm_base_placement/config/rbp_base_placement.yaml",
            "Modules/baselines/irm_base_placement/config/rbp_smoke_scenarios.yaml",
            "Modules/baselines/irm_base_placement/src/irm_base_placement/model.py",
            "Modules/baselines/irm_base_placement/src/irm_base_placement/map_generation.py",
            "Modules/baselines/irm_base_placement/src/deterministic_ik_service.cpp",
            "Modules/baselines/irm_base_placement/scripts/rbp_base_placement_node.py",
            "Modules/baselines/irm_base_placement/scripts/generate_reachability_map.py",
            "Modules/baselines/irm_base_placement/launch/generate_reachability_map.launch",
            "Modules/baselines/irm_base_placement/launch/rbp_ground_downstream.launch",
        }
        self.assertEqual(required - locked, set())

    def test_paper_artifact_lock_covers_scientific_freeze_contracts(self):
        locked = set(json.loads(
            (ROOT / "manifests/paper-artifact-lock.json").read_text())["files"])
        required = {
            "Scripts/build_paper_baseline.sh",
            "docs/GT_INFORMATION_POLICY.md",
            "docs/FINAL_SCIENTIFIC_FREEZE_AUDIT.md",
            "Modules/aerial_ground_bridge/scripts/shared_world_preflight_gate.py",
            "Modules/paper_benchmark/config/gt_consumers.yaml",
            "Modules/paper_benchmark/scripts/audit_ground_truth_consumers.py",
            "Modules/paper_benchmark/scripts/audit_rbp_naming.py",
            "Modules/paper_benchmark/src/paper_benchmark/gt_policy.py",
            "Modules/paper_benchmark/src/paper_benchmark/paper_experiment.py",
            "Modules/paper_benchmark/src/paper_benchmark/analysis.py",
            "Modules/paper_benchmark/src/paper_benchmark/plotting.py",
            "Modules/paper_benchmark/analysis/analyze_benchmark.py",
            "Modules/paper_benchmark/analysis/plot_benchmark.py",
            "Modules/system_baseline_freeze/scripts/startup_stow_node.py",
            "Modules/system_baseline_freeze/scripts/brick_stability_gate_node.py",
            "Modules/system_baseline_freeze/scripts/baseline_trial_orchestrator.py",
            "Modules/system_baseline_freeze/scripts/ground_pick_node_scientific.py",
            "Modules/system_baseline_freeze/scripts/trial_ground_truth_evaluator.py",
            "Modules/system_baseline_freeze/scripts/prepare_scientific_ground_overlay.py",
            "Modules/system_baseline_freeze/compat/noetic/guarded_attachment_gt_isolation.patch",
            "Modules/system_baseline_freeze/compat/noetic/brick_pick_gt_isolation.patch",
        }
        for split in ("pilot", "formal"):
            for family in ("O0T0", "O1T0", "O0T1", "O1T1", "T2"):
                required.add(
                    "Modules/paper_benchmark/config/paper_experiments/"
                    f"{split}/{family}.yaml")
        self.assertEqual(required - locked, set())

    def test_generated_and_nested_git_directories_are_absent(self):
        forbidden = {"build", "devel", "install", "logs", "__pycache__"}
        violations = [
            str(path.relative_to(ROOT))
            for path in tracked_files()
            if forbidden.intersection(path.relative_to(ROOT).parts)
            or ".git" in path.relative_to(ROOT).parts
        ]
        self.assertEqual(violations, [])

    def test_unused_airsim_prebuilt_tree_is_absent(self):
        self.assertFalse((ROOT / "Simulator/airsim_simulator").exists())

    def test_no_github_blocking_file_size(self):
        oversized = []
        for path in tracked_files():
            if path.is_file() and path.stat().st_size >= 100 * 1024 * 1024:
                oversized.append(str(path.relative_to(ROOT)))
        self.assertEqual(oversized, [])

    def test_no_obvious_private_key_or_token(self):
        pattern = re.compile(
            rb"BEGIN (?:RSA |OPENSSH |EC )?PRIVATE KEY|"
            rb"github_pat_[A-Za-z0-9_]{20,}|gh[pousr]_[A-Za-z0-9]{20,}"
        )
        hits = []
        for path in tracked_files():
            if not path.is_file():
                continue
            try:
                data = path.read_bytes()
            except OSError:
                continue
            if pattern.search(data):
                hits.append(str(path.relative_to(ROOT)))
        self.assertEqual(hits, [])


if __name__ == "__main__":
    unittest.main()
