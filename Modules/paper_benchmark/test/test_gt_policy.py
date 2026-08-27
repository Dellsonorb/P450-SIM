#!/usr/bin/env python3
import pathlib
import tempfile
import unittest

import yaml

from paper_benchmark.gt_policy import (
    CATEGORIES,
    GroundTruthPolicyError,
    InformationBoundary,
    audit_consumers,
    load_inventory,
    render_markdown,
)


ROOT = pathlib.Path(__file__).resolve().parents[1]
REPOSITORY = ROOT.parents[1]


class InformationBoundaryTest(unittest.TestCase):
    def test_exact_policy_categories(self):
        self.assertEqual(
            CATEGORIES,
            ("EGO_STATE", "PRE_TRIAL", "EVALUATOR", "FORBIDDEN"),
        )

    def test_one_way_t0_allows_ego_and_blocks_target_pretrial_read(self):
        boundary = InformationBoundary()
        boundary.begin_pretrial()
        boundary.authorize("PRE_TRIAL", "brick spawn and settling")
        boundary.mark_t0(123.5)
        boundary.authorize("EGO_STATE", "P450 perfect localization")
        with self.assertRaisesRegex(GroundTruthPolicyError, "after t0"):
            boundary.authorize("PRE_TRIAL", "brick pose")
        with self.assertRaisesRegex(GroundTruthPolicyError, "FORBIDDEN"):
            boundary.authorize("FORBIDDEN", "brick attachment")
        self.assertEqual(boundary.t0_ros_time, 123.5)

    def test_evaluator_is_explicit_and_terminal(self):
        boundary = InformationBoundary()
        boundary.begin_pretrial()
        boundary.mark_t0(8.0)
        with self.assertRaisesRegex(GroundTruthPolicyError, "EVALUATOR phase"):
            boundary.authorize("EVALUATOR", "lift height")
        boundary.begin_evaluator()
        boundary.authorize("EVALUATOR", "lift height")
        with self.assertRaisesRegex(GroundTruthPolicyError, "cannot return"):
            boundary.begin_pretrial()


class ConsumerAuditTest(unittest.TestCase):
    def test_inventory_has_no_forbidden_active_consumers(self):
        inventory = load_inventory(ROOT / "config" / "gt_consumers.yaml")
        self.assertGreaterEqual(len(inventory.scan_files), 8)
        self.assertGreaterEqual(len(inventory.consumers), 10)
        report = audit_consumers(REPOSITORY, inventory)
        self.assertEqual(report["unclassified_matches"], [])
        self.assertEqual(report["missing_declared_matches"], [])
        self.assertEqual(report["active_forbidden_count"], 0)
        markdown = render_markdown(inventory, report)
        self.assertIn("| file/node | interface | information | category | affects decision? |", markdown)
        self.assertIn("FORBIDDEN consumer count: **0**", markdown)
        self.assertIn("simulation perfect ego-localization assumption", markdown)

    def test_unclassified_gazebo_cpp_api_fails_audit(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            source = root / "runtime.cpp"
            source.write_text(
                "auto target = brick->WorldPose();\n", encoding="utf-8"
            )
            inventory_path = root / "inventory.yaml"
            inventory_path.write_text(
                yaml.safe_dump({
                    "schema_version": 1,
                    "scan_files": ["runtime.cpp"],
                    "consumers": [],
                }),
                encoding="utf-8",
            )
            report = audit_consumers(root, load_inventory(inventory_path))
            self.assertEqual(len(report["unclassified_matches"]), 1)
            self.assertEqual(
                report["unclassified_matches"][0]["interface"],
                "Gazebo WorldPose()",
            )

    def test_declared_pattern_must_exist(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            (root / "runtime.py").write_text("pass\n", encoding="utf-8")
            inventory_path = root / "inventory.yaml"
            inventory_path.write_text(
                yaml.safe_dump({
                    "schema_version": 1,
                    "scan_files": ["runtime.py"],
                    "consumers": [{
                        "id": "missing",
                        "file": "runtime.py",
                        "node": "runtime",
                        "interface": "/gazebo/model_states",
                        "information": "brick pose",
                        "category": "PRE_TRIAL",
                        "affects_decision": True,
                        "pattern": "/gazebo/model_states",
                        "active": True,
                    }],
                }),
                encoding="utf-8",
            )
            report = audit_consumers(root, load_inventory(inventory_path))
            self.assertEqual(report["unclassified_matches"], [])
            self.assertEqual(report["missing_declared_matches"], ["missing"])


if __name__ == "__main__":
    unittest.main()
