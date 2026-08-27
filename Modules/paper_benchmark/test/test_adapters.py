#!/usr/bin/env python3
import pathlib
import json
import subprocess
import tempfile
import unittest
from unittest import mock

from paper_benchmark.adapters import (
    AdapterError,
    AdapterRegistry,
    TaskAwareAdapter,
)
from paper_benchmark.schema import validate_scenario

from test_schema import valid_scenario


class AdapterTest(unittest.TestCase):
    def setUp(self):
        self.registry = AdapterRegistry()
        self.scenario = validate_scenario(valid_scenario()).data

    def test_registry_has_exact_frozen_methods(self):
        self.assertEqual(set(self.registry.methods), {
            "ground_only", "pose_only_uav", "aerial_bev", "rbp",
            "task_aware"})

    def test_rbp_is_sampled_ik_reachability_without_m4_or_m5(self):
        adapter = self.registry.resolve("rbp")
        self.assertEqual("reachability_based_base_placement",
                         adapter.adapter_name)
        self.assertEqual("sampled_reachability_ik", adapter.candidate_policy)
        self.assertIn("/rbp_base_placement", adapter.required_nodes)
        self.assertNotIn("/task_aware_approach", adapter.required_nodes)
        self.assertNotIn("/m5_aerial_traversability", adapter.required_nodes)

    def test_aerial_bev_is_single_pose_only_candidate(self):
        adapter = self.registry.resolve("aerial_bev")
        self.assertEqual(adapter.adapter_name, "aerial_bev_single_candidate")
        self.assertEqual(adapter.candidate_policy, "pose_only_single_candidate")
        self.assertTrue(adapter.dynamic_demo_validated)

    def test_all_five_baselines_have_bounded_runtime_entrypoints(self):
        self.assertTrue(self.registry.resolve("task_aware").dynamic_demo_validated)
        repo = pathlib.Path(__file__).resolve().parents[3]
        with mock.patch.object(
                TaskAwareAdapter, "_external_component_identity",
                return_value={"test": {"clean": True}}):
            for method in ("ground_only", "pose_only_uav", "aerial_bev",
                           "rbp"):
                adapter = self.registry.resolve(method)
                self.assertTrue(adapter.dynamic_demo_validated)
                spec = adapter.build_command(repo, pathlib.Path("/trial"), False)
                self.assertEqual(spec.command[0], str(
                    repo / "Modules/paper_benchmark/scripts/run_internal_baseline.bash"))
                self.assertIn(method, spec.command)
                self.assertEqual(spec.runtime_identity["benchmark_method"], method)
                self.assertTrue(spec.runtime_identity["source_roots"])

    def test_method_specific_graph_contracts_do_not_require_disabled_modules(self):
        ground = self.registry.resolve("ground_only").required_nodes
        pose = self.registry.resolve("pose_only_uav").required_nodes
        bev = self.registry.resolve("aerial_bev").required_nodes
        rbp = self.registry.resolve("rbp").required_nodes
        task = self.registry.resolve("task_aware").required_nodes
        self.assertIn("/initial_discovery", ground)
        self.assertNotIn("/uav1/mavros", ground)
        self.assertIn("/uav1/mavros", pose)
        self.assertNotIn("/m5_aerial_traversability", pose)
        self.assertNotIn("/task_aware_approach", pose)
        self.assertIn("/m5_aerial_traversability", bev)
        self.assertIn("/paper_aerial_bev_gate", bev)
        self.assertNotIn("/task_aware_approach", bev)
        self.assertIn("/rbp_base_placement", rbp)
        self.assertNotIn("/m5_aerial_traversability", rbp)
        self.assertIn("/task_aware_approach", task)

    def test_task_aware_builds_only_vetted_frozen_command(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            runner = root / "Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash"
            runner.parent.mkdir(parents=True)
            runner.write_text("#!/bin/bash\n")
            runner.chmod(0o755)
            adapter = TaskAwareAdapter()
            adapter.validate(self.scenario)
            with mock.patch.object(
                    TaskAwareAdapter, "_external_component_identity",
                    return_value={"test": {"clean": True}}):
                spec = adapter.build_command(root, root / "trial", gui=False)
            self.assertEqual(spec.name, "task_aware_frozen_baseline")
            self.assertEqual(spec.command, (
                str(runner), "--scenario-id", "clear_nominal_side_up",
                "--run-dir", str(root / "trial" / "raw"), "--gui=false"))
            self.assertNotIn("command", self.scenario)

    def test_task_aware_binds_rendered_runtime_to_hashed_scenario(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            raw = root / "raw"
            raw.mkdir()
            scenario = self.scenario
            (raw / "scenario.yaml").write_text(
                "id: clear_nominal_side_up\n"
                "brick_pose: [1.3, 0.0, 0.0575, 0.0]\nobstacles: []\n")
            (raw / "aerial-scenario.yaml").write_text(
                "scenario_id: clear_nominal_side_up\n")
            rendered = {
                "viewpoints": [
                    {"id": item["id"],
                     "position": item["command_pose"][:3],
                     "yaw": item["command_pose"][3]}
                    for item in scenario["perception"]["viewpoints"]
                ]
            }
            (raw / "viewpoint.yaml").write_text(
                __import__("yaml").safe_dump(rendered))
            (raw / "render.json").write_text(json.dumps({
                "scenario_id": scenario["id"],
                "brick_pose": scenario["environment"]["brick"]["pose"],
                "viewpoint_ids": [item["id"] for item in
                                  scenario["perception"]["viewpoints"]],
                "viewpoint_world_poses": [item["world_pose"] for item in
                                          scenario["perception"]["viewpoints"]],
            }))
            snapshots = {
                item["id"]: {"stamp_ns": index + 1, "width": 1,
                              "height": 1, "free_count": 1,
                              "occupied_count": 0, "unknown_count": 0}
                for index, item in enumerate(
                    scenario["perception"]["viewpoints"])
            }
            (raw / "m5-audit.json").write_text(json.dumps({
                "view_snapshots": snapshots,
                "viewpoint_sequence_history": [{
                    "viewpoint_ids": list(snapshots),
                    "completed_viewpoints": list(snapshots),
                }],
            }))
            audit = TaskAwareAdapter().validate_runtime_evidence(scenario, root)
            self.assertTrue(audit["complete"])
            self.assertEqual(audit["viewpoint_ids"],
                             ["north_center", "north_east", "corridor_east"])

            rendered["viewpoints"].pop()
            (raw / "viewpoint.yaml").write_text(
                __import__("yaml").safe_dump(rendered))
            with self.assertRaisesRegex(AdapterError, "runtime scenario"):
                TaskAwareAdapter().validate_runtime_evidence(scenario, root)

    def test_task_aware_rejects_scenario_that_frozen_runner_cannot_render(self):
        scenario = valid_scenario()
        scenario["environment"]["brick"]["pose"][0] = 1.31
        with self.assertRaisesRegex(AdapterError, "frozen demo geometry"):
            TaskAwareAdapter().validate(validate_scenario(scenario).data)

    def test_method_mismatch_is_rejected(self):
        with self.assertRaisesRegex(AdapterError, "method"):
            self.registry.resolve("task_aware").validate({
                **self.scenario, "task": {"method": "ground_only"}})

    def test_terminal_contract_requires_physical_lift_acceptance(self):
        contract = self.registry.resolve("task_aware").terminal_contract()
        self.assertEqual(contract.result_path, "raw/result.json")
        self.assertEqual(contract.acceptance_path, "raw/acceptance.json")
        self.assertEqual(contract.minimum_lift, 0.10)

    def test_publication_snapshot_uses_byte_identical_authoritative_runtime(self):
        repo = pathlib.Path(__file__).resolve().parents[3]
        anchor = subprocess.run(
            ["git", "-C", str(repo), "cat-file", "-e", "119926c8^{commit}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            check=False).returncode == 0
        external = {
            "px4": {"clean": True},
            "prometheus": {"clean": True},
        }
        with mock.patch.object(
                TaskAwareAdapter, "_external_component_identity",
                return_value=external):
            spec = TaskAwareAdapter().build_command(
                repo, pathlib.Path("/trial"), False)
        self.assertEqual(pathlib.Path(spec.command[0]).parents[3], repo)
        self.assertTrue(spec.runtime_identity["source_equivalent"])
        self.assertEqual(spec.runtime_identity["required_history_anchor"],
                         "119926c8")
        self.assertEqual(
            spec.runtime_identity["history_anchor_present"], anchor)
        self.assertEqual(
            {(item["protocol"], item["port"]) for item in
             spec.runtime_identity["fixed_network_ports"]},
            {("tcp", 4560), ("udp", 14540), ("udp", 14560),
             ("udp", 14580), ("udp", 18570), ("udp", 14280),
             ("udp", 13030)})
        roots = spec.runtime_identity["source_roots"]
        self.assertEqual(set(roots), {
            "Modules/system_baseline_freeze",
            "Modules/task_aware_approach",
            "Modules/aerial_traversability",
            "Modules/ground_aerial_benchmark",
            "Modules/aerial_ground_bridge",
            "Modules/brick_aerial_perception",
            "Simulator/gazebo_simulator",
            "Modules/uav_control",
        })
        self.assertTrue(all(item["equivalent"] for item in roots.values()))
        self.assertIn("px4", spec.runtime_identity["external_components"])
        self.assertIn("prometheus", spec.runtime_identity["external_components"])


if __name__ == "__main__":
    unittest.main()
