#!/usr/bin/env python3
import os
import pathlib
import unittest
import xml.etree.ElementTree as ET


ROOT = pathlib.Path(__file__).resolve().parents[1]


class RuntimeContractTest(unittest.TestCase):
    def test_method_runtime_entrypoints_exist_and_are_installed(self):
        scripts = (
            ROOT / "scripts/paper_trial_orchestrator.py",
            ROOT / "scripts/aerial_bev_action_gate_node.py",
            ROOT / "scripts/run_internal_baseline.bash",
        )
        cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        for script in scripts:
            self.assertTrue(script.is_file(), script)
            self.assertTrue(os.access(script, os.X_OK), script)
            self.assertIn(str(script.relative_to(ROOT)), cmake)
        self.assertIn("install(DIRECTORY launch", cmake)

    def test_all_paper_launch_files_are_well_formed(self):
        expected = (
            "paper_trial.launch",
            "pose_only_ground_downstream.launch",
            "aerial_bev_ground_downstream.launch",
            "ground_discovery_side_up.launch",
            "multiview_pose_source.launch",
        )
        for name in expected:
            path = ROOT / "launch" / name
            self.assertTrue(path.is_file(), path)
            self.assertEqual(ET.parse(path).getroot().tag, "launch")

    def test_orchestrator_maps_frozen_internal_and_isolated_rbp_compositions(self):
        source = (ROOT / "scripts/paper_trial_orchestrator.py").read_text(
            encoding="utf-8")
        self.assertIn('"ground_only": "ground"', source)
        self.assertIn('"pose_only_uav": "aerial"', source)
        self.assertIn('"aerial_bev": "aerial"', source)
        self.assertIn('"rbp": "aerial"', source)
        self.assertIn('"pose_only_ground_downstream.launch"', source)
        self.assertIn('"aerial_bev_ground_downstream.launch"', source)
        self.assertIn('"rbp_ground_downstream.launch"', source)
        self.assertNotIn('"irm": "aerial"', source)
        self.assertIn('"ground_discovery_side_up.launch"', source)
        self.assertIn('"multiview_pose_source.launch"', source)
        self.assertIn("unsupported paper benchmark method", source)
        self.assertIn("bootstrap_strategy", source)
        self.assertIn("self.source_gate = type(self.source_gate)", source)
        self.assertIn("M3TrialOrchestrator._run_downstream(self)", source)

    def test_pose_only_composition_has_no_m4_or_m5_runtime(self):
        downstream = (ROOT / "launch/pose_only_ground_downstream.launch").read_text(
            encoding="utf-8")
        source = (ROOT / "launch/multiview_pose_source.launch").read_text(
            encoding="utf-8")
        combined = downstream + source
        self.assertIn("baseline_ground_downstream.launch", downstream)
        self.assertIn("approach_pose_node.py", downstream)
        self.assertIn("aerial_viewpoint_mission_multiview.py", source)
        self.assertIn('name="vehicle" value="p450_D435i_mid360"', source)
        self.assertNotIn("task_aware_approach_multiview_node.py", combined)
        self.assertNotIn("aerial_traversability_node.py", combined)
        self.assertNotIn("m5_aerial_traversability", combined)

    def test_pose_only_preserves_the_ready_sequence_used_for_handoff(self):
        source = (ROOT / "scripts/paper_trial_orchestrator.py").read_text(
            encoding="utf-8")
        self.assertIn("self.pose_only_ready_sequence = None", source)
        self.assertIn("self.pose_only_ready_sequence = copy.deepcopy(", source)
        self.assertIn("self.viewpoint_sequence_status)", source)
        self.assertIn('result["viewpoint_sequence_status"] = copy.deepcopy(',
                      source)
        self.assertIn("self.pose_only_ready_sequence)", source)

    def test_aerial_bev_is_one_frozen_candidate_plus_independent_gate(self):
        source = (ROOT / "launch/aerial_bev_ground_downstream.launch").read_text(
            encoding="utf-8")
        self.assertIn("approach_pose_node.py", source)
        self.assertIn("aerial_bev_action_gate_node.py", source)
        self.assertIn("/paper/aerial_bev_move_base", source)
        self.assertNotIn("task_aware_approach_node.py", source)
        self.assertNotIn("task_aware_approach_multiview_node.py", source)
        orchestrator = (
            ROOT / "scripts/paper_trial_orchestrator.py").read_text(
                encoding="utf-8")
        self.assertNotIn('"aerial_bev_single_candidate" if', orchestrator)
        self.assertIn('"pose_only_single_candidate" if', orchestrator)

    def test_aerial_bev_records_exact_multiview_map_evidence(self):
        launch = (ROOT / "launch/paper_trial.launch").read_text(
            encoding="utf-8")
        runner = (ROOT / "scripts/run_internal_baseline.bash").read_text(
            encoding="utf-8")
        self.assertIn('<arg name="m5_audit_file"/>', launch)
        self.assertIn('name="paper_m5_evidence_monitor"', launch)
        self.assertIn('type="m5_step3_smoke_monitor.py"', launch)
        self.assertIn("m5_audit_file:=\"${RUN_ROOT}/m5-audit.json\"", runner)

    def test_ground_discovery_overrides_side_up_geometry_after_configs(self):
        source = (ROOT / "launch/ground_discovery_side_up.launch").read_text(
            encoding="utf-8")
        self.assertIn("ground_discovery_phase.launch", source)
        self.assertIn('name="brick_orientation_mode" value="side_up"', source)
        self.assertIn('name="brick_length" value="0.240"', source)
        self.assertIn('name="brick_width" value="0.115"', source)
        self.assertIn('name="brick_height" value="0.053"', source)

    def test_version_probe_does_not_trip_pipefail_with_head_sigpipe(self):
        source = (ROOT / "scripts/run_internal_baseline.bash").read_text(
            encoding="utf-8")
        self.assertNotIn("gzserver --version | head", source)
        self.assertIn("gzserver --version 2>/dev/null || true", source)
        self.assertIn("GAZEBO_VERSION_OUTPUT", source)

    def test_internal_runner_rebinds_compiled_prometheus_controller(self):
        source = (ROOT / "scripts/run_internal_baseline.bash").read_text(
            encoding="utf-8")
        self.assertIn(
            'devel/lib/prometheus_uav_control/uav_control_main', source)
        self.assertIn(
            'SOURCE_LIBEXEC}/lib/prometheus_uav_control/uav_control_main',
            source)
        self.assertIn('test -x "${UAV_CONTROL_BINARY}"', source)

    def test_internal_runner_binds_ground_source_hash_to_overlay(self):
        source = (ROOT / "scripts/run_internal_baseline.bash").read_text(
            encoding="utf-8")
        self.assertIn('GROUND_SOURCE_SHA=', source)
        self.assertIn('overlay-manifest.json', source)
        self.assertIn(
            '"ground_source_sha256": "${GROUND_SOURCE_SHA}"', source)

    def test_ground_orchestrator_and_aerial_preflight_latch_t0_before_source(self):
        source = (ROOT / "scripts/paper_trial_orchestrator.py").read_text(
            encoding="utf-8")
        preflight = (ROOT.parent / "aerial_ground_bridge" / "scripts" /
                     "shared_world_preflight_gate.py").read_text(
                         encoding="utf-8")
        self.assertIn("def _mark_information_t0", source)
        ground = source.split("def _run_ground_source", 1)[1].split(
            "def _run_pose_only_aerial_source", 1)[0]
        self.assertLess(ground.index("_mark_information_t0"),
                        ground.index("super()._run_ground_source"))
        coordinate = preflight.split("def _coordinate_start", 1)[1].split(
            "def _release_sampling", 1)[0]
        self.assertLess(coordinate.index("self.mark_t0()"),
                        coordinate.index("self.start_mission()"))


if __name__ == "__main__":
    unittest.main()
