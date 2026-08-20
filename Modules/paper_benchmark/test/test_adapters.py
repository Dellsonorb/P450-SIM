#!/usr/bin/env python3
import pathlib
import subprocess
import tempfile
import unittest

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
            "ground_only", "pose_only_uav", "aerial_bev", "task_aware"})

    def test_aerial_bev_is_single_pose_only_candidate(self):
        adapter = self.registry.resolve("aerial_bev")
        self.assertEqual(adapter.adapter_name, "aerial_bev_single_candidate")
        self.assertEqual(adapter.candidate_policy, "pose_only_single_candidate")
        self.assertFalse(adapter.dynamic_demo_validated)

    def test_only_task_aware_dynamic_demo_is_enabled(self):
        self.assertTrue(self.registry.resolve("task_aware").dynamic_demo_validated)
        for method in ("ground_only", "pose_only_uav", "aerial_bev"):
            with self.assertRaisesRegex(AdapterError, "not dynamically validated"):
                self.registry.resolve(method).build_command(
                    pathlib.Path("/repo"), pathlib.Path("/trial"), False)

    def test_task_aware_builds_only_vetted_frozen_command(self):
        with tempfile.TemporaryDirectory() as directory:
            root = pathlib.Path(directory)
            runner = root / "Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash"
            runner.parent.mkdir(parents=True)
            runner.write_text("#!/bin/bash\n")
            runner.chmod(0o755)
            adapter = TaskAwareAdapter()
            adapter.validate(self.scenario)
            spec = adapter.build_command(root, root / "trial", gui=False)
            self.assertEqual(spec.name, "task_aware_frozen_baseline")
            self.assertEqual(spec.command, (
                str(runner), "--scenario-id", "clear_nominal_side_up",
                "--run-dir", str(root / "trial" / "raw"), "--gui=false"))
            self.assertNotIn("command", self.scenario)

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
        spec = TaskAwareAdapter().build_command(repo, pathlib.Path("/trial"), False)
        if not anchor:
            self.assertNotEqual(pathlib.Path(spec.command[0]).parents[3], repo)
            self.assertTrue(spec.runtime_identity["source_equivalent"])
            self.assertEqual(spec.runtime_identity["required_history_anchor"],
                             "119926c8")
        self.assertEqual(
            {(item["protocol"], item["port"]) for item in
             spec.runtime_identity["fixed_network_ports"]},
            {("tcp", 4560), ("udp", 14540), ("udp", 14560),
             ("udp", 14580), ("udp", 18570), ("udp", 14280),
             ("udp", 13030)})


if __name__ == "__main__":
    unittest.main()
