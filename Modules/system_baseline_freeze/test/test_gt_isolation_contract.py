#!/usr/bin/env python3
import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
REPOSITORY = ROOT.parents[1]


class GroundTruthIsolationContractTest(unittest.TestCase):
    def test_startup_stow_uses_only_task_pose_for_optional_brick_guard(self):
        source = (ROOT / "scripts/startup_stow_node.py").read_text(
            encoding="utf-8")
        self.assertNotIn("GetModelState", source)
        self.assertNotIn("/gazebo/get_model_state", source)
        self.assertIn("task_brick_pose_topic", source)
        self.assertIn("TASK_POSE", source)
        self.assertIn("baseline_startup_ground_guard", source)

    def test_attachment_patch_removes_brick_world_pose_from_decision(self):
        patch = (ROOT / "compat/noetic/guarded_attachment_gt_isolation.patch").read_text(
            encoding="utf-8")
        self.assertIn("left_contact_position_sum", patch)
        self.assertIn("right_contact_position_sum", patch)
        self.assertIn("Contact enclosure", patch)
        removed_lines = "\n".join(
            line[1:] for line in patch.splitlines() if line.startswith("-")
        )
        added_lines = "\n".join(
            line[1:] for line in patch.splitlines() if line.startswith("+")
        )
        self.assertIn("brick->WorldPose()", removed_lines)
        self.assertNotIn("brick->WorldPose()", added_lines)
        self.assertIn("opposed_contact_normals", added_lines)
        self.assertIn("maximum_penetration", added_lines)

    def test_pick_patch_splits_runtime_completion_from_gt_lift(self):
        patch = (ROOT / "compat/noetic/brick_pick_gt_isolation.patch").read_text(
            encoding="utf-8")
        removed_lines = "\n".join(
            line[1:] for line in patch.splitlines() if line.startswith("-")
        )
        added_lines = "\n".join(
            line[1:] for line in patch.splitlines() if line.startswith("+")
        )
        self.assertIn("/gazebo/get_model_state", removed_lines)
        self.assertNotIn("/gazebo/get_model_state", added_lines)
        self.assertIn("runtime_task_state", added_lines)
        self.assertIn("RUNTIME_SUCCESS", added_lines)
        self.assertNotIn("minimum_brick_lift", added_lines)

    def test_ground_runtime_wrapper_never_reads_gazebo_truth(self):
        source = (ROOT / "scripts/ground_pick_node_scientific.py").read_text(
            encoding="utf-8")
        self.assertNotIn("GetModelState", source)
        self.assertNotIn("get_model_state", source)
        self.assertIn("runtime_task_state", source)
        self.assertIn("evaluator_task_outcome", source)
        self.assertIn("[RUNTIME_SUCCESS]", source)

    def test_trial_orchestrator_enforces_target_truth_phase_boundary(self):
        source = (ROOT / "scripts/baseline_trial_orchestrator.py").read_text(
            encoding="utf-8")
        self.assertIn('self.information_phase = "PRE_TRIAL_VALIDATION"', source)
        self.assertIn('self.information_phase = "ROBOT_EXECUTION"', source)
        self.assertIn('self.information_phase = "EVALUATOR"', source)
        self.assertIn("TARGET_GT_FORBIDDEN_AFTER_T0", source)
        model_state = source.split("def _model_state", 1)[1].split(
            "\n    def ", 1)[0]
        self.assertIn("self._target_truth_models()", model_state)
        self.assertIn('self.information_phase == "ROBOT_EXECUTION"', model_state)

    def test_evaluator_is_output_only_and_not_a_control_dependency(self):
        evaluator = (ROOT / "scripts/trial_ground_truth_evaluator.py").read_text(
            encoding="utf-8")
        launch = (ROOT / "../paper_benchmark/launch/paper_trial.launch").read_text(
            encoding="utf-8")
        downstream = (ROOT / "launch/baseline_ground_downstream.launch").read_text(
            encoding="utf-8")
        self.assertIn("/gazebo/model_states", evaluator)
        self.assertIn("evaluator_task_outcome", evaluator)
        self.assertNotIn("Publisher", evaluator)
        self.assertNotIn("Service", evaluator)
        self.assertIn("trial_ground_truth_evaluator.py", launch)
        self.assertNotIn("evaluator", downstream)

    def test_overlay_builder_applies_exact_scientific_patches(self):
        script = (ROOT / "scripts/prepare_scientific_ground_overlay.py").read_text(
            encoding="utf-8")
        runner = (REPOSITORY / "Modules/paper_benchmark/scripts/run_internal_baseline.bash").read_text(
            encoding="utf-8")
        launch = (ROOT / "launch/baseline_ground_downstream.launch").read_text(
            encoding="utf-8")
        self.assertIn("guarded_attachment_gt_isolation.patch", script)
        self.assertIn("brick_pick_gt_isolation.patch", script)
        self.assertIn("set(patch_records) != set(PATCHES)", script)
        self.assertIn("ground_pick_node_scientific.py", launch)
        self.assertIn("scientific-isolation-manifest.json", runner)

    def test_public_clean_build_uses_scientific_overlay(self):
        build = (REPOSITORY / "Scripts/build_paper_baseline.sh").read_text(
            encoding="utf-8")
        self.assertIn("prepare_scientific_ground_overlay.py", build)
        self.assertNotIn("prepare_ground_noetic_overlay.py", build)


if __name__ == "__main__":
    unittest.main()
