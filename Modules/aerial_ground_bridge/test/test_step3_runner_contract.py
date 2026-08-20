#!/usr/bin/env python3

import pathlib
import os
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class Step3RunnerContractTest(unittest.TestCase):
    def test_single_runner_is_clean_bounded_and_uses_complete_overlay(self):
        source = (PACKAGE / "scripts" / "run_m2_step3_single.bash").read_text()
        for token in (
                "set -euo pipefail",
                "ground_complete_overlay.yaml",
                "m2_ground_complete_noetic_overlay",
                "test -z \"$(git -C \"${GROUND_ROOT}\" status",
                "test -z \"$(git -C \"${REPO_ROOT}\" status",
                "test ! -e \"${RUN_ROOT}\"",
                "timeout --signal=INT --kill-after=20s 460s",
                "m2_step3_shared_world.launch",
                "m2_step3_scenario.yaml",
                "m2_step3_viewpoint.yaml",
                "result_file:=",
                "provenance_file:=",
                "write_m2_step3_manifest.py",
                "LAUNCH_EXIT_CODE",
                "${REPO_ROOT}/Modules/brick_aerial_perception/src",
                'SYSTEM_RUNTIME_PATH="/opt/ros/noetic/bin:',
                'export PATH="${SYSTEM_RUNTIME_PATH}"',
                "unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME",
                "--bunker-mobile-manipulation-plugin",
                "compat/noetic/bunker_planar_drive_plugin.cpp",
                'export GAZEBO_PLUGIN_PATH="${OVERLAY_ROOT}/devel/lib:',
                "libm2_bunker_mobile_manipulation_plugin.so",
        ):
            self.assertIn(token, source)
        self.assertGreater(
            source.rindex('export PATH="${SYSTEM_RUNTIME_PATH}"'),
            source.index('source "${PX4_ROOT}/Tools/setup_gazebo.bash"'),
        )
        self.assertNotIn("manual_brick_pose", source)
        self.assertNotIn("/brick_pose", source)

    def test_step3_safe_viewpoint_is_clear_of_the_manipulation_workspace(self):
        import math
        import yaml
        scenario = yaml.safe_load(
            (PACKAGE / "config" / "m2_step3_scenario.yaml").read_text())
        viewpoint = yaml.safe_load(
            (PACKAGE / "config" / "m2_step3_viewpoint.yaml").read_text())
        self.assertEqual(
            scenario["viewpoint"]["id"], viewpoint["viewpoints"][0]["id"])
        self.assertEqual(
            scenario["viewpoint"]["command_pose"][:3],
            viewpoint["viewpoints"][0]["position"])
        self.assertEqual(
            scenario["viewpoint"]["command_pose"][3],
            viewpoint["viewpoints"][0]["yaw"])
        brick_x, brick_y = scenario["brick_pose"][:2]
        work_distance = 0.82
        expected_bunker = (brick_x - work_distance, brick_y)
        p450 = scenario["viewpoint"]["world_pose"]
        clearance = math.hypot(
            p450[0] - expected_bunker[0], p450[1] - expected_bunker[1])
        self.assertGreaterEqual(
            clearance, scenario["geometry"]["p450_manipulation_clearance"])

    def test_manifest_writer_and_runner_are_installed(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        for script in (
                "scripts/run_m2_step3_single.bash",
                "scripts/run_m2_step3_matrix.py",
                "scripts/write_m2_step3_manifest.py"):
            self.assertIn(script, cmake)

    def test_matrix_runner_is_bounded_uses_external_trial_root_and_fails_closed(self):
        source = (PACKAGE / "scripts" / "run_m2_step3_matrix.py").read_text()
        for token in (
                "m2_step3_matrix.yaml", "run_m2_step3_single.bash",
                "M2_STEP3_RUN_PARENT", "tempfile.mkdtemp",
                "summarize_matrix", "acceptance_passed",
                "subprocess.run", "ground_git_head", "matrix_manifest.json"):
            self.assertIn(token, source)
        self.assertNotIn("check=False", source)

    def test_matrix_has_five_unique_visible_safe_viewpoint_combinations(self):
        import math
        import yaml
        document = yaml.safe_load(
            (PACKAGE / "config" / "m2_step3_matrix.yaml").read_text())
        scenarios = document["scenarios"]
        self.assertEqual(5, document["expected_count"])
        self.assertEqual(5, len(scenarios))
        self.assertEqual(5, len(set(item["id"] for item in scenarios)))
        for item in scenarios:
            brick = item["brick_pose"]
            p450 = item["p450_initial"]
            world = item["viewpoint_world_pose"]
            command = item["viewpoint_command_pose"]
            self.assertEqual(p450[:2], world[:2])
            self.assertEqual(command[:2], [0.0, 0.0])
            expected_yaw = math.atan2(brick[1] - world[1],
                                      brick[0] - world[0])
            self.assertAlmostEqual(expected_yaw, world[3], places=6)
            self.assertAlmostEqual(expected_yaw, command[3], places=6)
            self.assertGreaterEqual(math.hypot(p450[0], p450[1]), 2.35)
            self.assertGreaterEqual(
                math.hypot(brick[0] - p450[0], brick[1] - p450[1]),
                2.45)

    def test_required_runtime_nodes_are_directly_executable(self):
        for relative_path in (
                "scripts/one_shot_relay_node.py",
                "scripts/shared_world_preflight_gate.py",
                "scripts/m2_step3_orchestrator.py"):
            path = PACKAGE / relative_path
            self.assertTrue(os.access(path, os.X_OK), relative_path)


if __name__ == "__main__":
    unittest.main()
