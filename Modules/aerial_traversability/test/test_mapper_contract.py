#!/usr/bin/env python3
import math
import unittest
from pathlib import Path

import numpy as np
import yaml

from aerial_traversability.validation import (
    compose_rigid_transforms,
    extrinsic_error,
    finite_json_value,
    rigid_transform_points,
    validate_rigid_transform,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NODE = PACKAGE_ROOT / "scripts" / "aerial_traversability_node.py"
CONFIG = PACKAGE_ROOT / "config" / "traversability.yaml"
MULTIVIEW_CONFIG = PACKAGE_ROOT / "config" / "multiview.yaml"


class MapperContractTest(unittest.TestCase):
    def test_composes_reused_link_extrinsic_with_simulated_sensor_origin(self):
        pitch = 0.35
        translation, quaternion = compose_rigid_transforms(
            (0.13, 0.0, 0.23),
            (0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0)),
            (0.0, 0.0, 0.05),
            (0.0, 0.0, 0.0, 1.0),
        )

        np.testing.assert_allclose(
            (0.13 + 0.05 * math.sin(pitch), 0.0,
             0.23 + 0.05 * math.cos(pitch)),
            translation,
            atol=1e-9,
        )
        np.testing.assert_allclose(
            (0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0)),
            quaternion,
            atol=1e-9,
        )

    def test_nonfinite_diagnostics_become_null_without_losing_status(self):
        self.assertIsNone(finite_json_value(float("inf")))
        self.assertIsNone(finite_json_value(float("nan")))
        self.assertEqual(0.125, finite_json_value(0.125))

    def test_rigid_transform_applies_rotation_and_translation(self):
        points = np.asarray([[1.0, 0.0, 0.0]], dtype=np.float64)
        half_sqrt = np.sqrt(0.5)
        transformed = rigid_transform_points(
            points,
            translation=(2.0, 3.0, 4.0),
            quaternion=(0.0, 0.0, half_sqrt, half_sqrt),
        )
        np.testing.assert_allclose([[2.0, 4.0, 4.0]], transformed, atol=1e-9)

    def test_rigid_transform_rejects_nonfinite_and_nonunit_quaternion(self):
        self.assertEqual(
            "NONFINITE_TRANSFORM",
            validate_rigid_transform((np.nan, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        )
        self.assertEqual(
            "INVALID_QUATERNION",
            validate_rigid_transform((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)),
        )
        self.assertEqual(
            "VALID",
            validate_rigid_transform((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        )

    def test_extrinsic_error_is_sign_invariant_and_detects_mismatch(self):
        translation_error, angle_error = extrinsic_error(
            (0.13, 0.0, 0.23),
            (0.0, 0.0, 0.0, -1.0),
            (0.13, 0.0, 0.23),
            (0.0, 0.0, 0.0, 1.0),
        )
        self.assertAlmostEqual(0.0, translation_error)
        self.assertAlmostEqual(0.0, angle_error)

        translation_error, angle_error = extrinsic_error(
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0),
            (0.13, 0.0, 0.23),
            (0.0, np.sin(0.175), 0.0, np.cos(0.175)),
        )
        self.assertGreater(translation_error, 0.2)
        self.assertGreater(angle_error, 0.3)

    def test_mapper_uses_original_stamp_and_never_time_zero(self):
        self.assertTrue(NODE.is_file(), "missing mapper node")
        source = NODE.read_text(encoding="utf-8")
        self.assertIn("message.header.stamp", source)
        self.assertIn("lookup_transform", source)
        self.assertIn("self.world_frame", source)
        self.assertNotIn("rospy.Time(0)", source)
        for forbidden in ("raytrace", "bresenham", "sensor_origin"):
            self.assertNotIn(forbidden, source.lower())

    def test_interfaces_are_independent_of_m4_and_ground(self):
        source = NODE.read_text(encoding="utf-8")
        for topic in (
            "/m5/aerial_traversability",
            "/m5/aerial_ground_points",
            "/m5/aerial_obstacle_points",
            "/m5/task_region",
            "/m5/status",
            "/m1_aerial_brick_pose/brick_pose",
        ):
            self.assertIn(topic, source)
        for forbidden in (
            "/bunker/approach_pose",
            "/move_base",
            'Publisher("/brick_pose"',
        ):
            self.assertNotIn(forbidden, source)

    def test_node_has_fail_closed_stale_and_plane_states(self):
        source = NODE.read_text(encoding="utf-8")
        for state in (
            "WAITING_FOR_TASK_CENTER",
            "TF_MISSING",
            "GROUND_PLANE_INVALID",
            "VALID",
            "STALE",
        ):
            self.assertIn(state, source)
        self.assertIn("unknown_only", source)
        self.assertIn("threading.RLock", source)

    def test_ground_plane_fit_uses_an_independent_bounded_window(self):
        source = NODE.read_text(encoding="utf-8")
        self.assertIn("PointCloudWindow", source)
        self.assertIn("~plane_evidence_window", source)
        self.assertIn("self.plane_window = PointCloudWindow(", source)
        self.assertNotIn(
            "self.plane_window = PointCloudWindow(self.grid.window)", source
        )
        self.assertIn("self.plane_window.add", source)
        self.assertIn("self.plane_window.reset()", source)
        self.assertIn("plane_fit_frame_count", source)

    def test_config_has_positive_column_evidence_and_brick_policy(self):
        self.assertTrue(CONFIG.is_file(), "missing mapper config")
        config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
        self.assertEqual("world", config["world_frame"])
        self.assertEqual("/m5/aerial_points", config["cloud_topic"])
        self.assertGreater(config["min_ground_points_per_cell"], 0)
        self.assertGreater(config["min_obstacle_points_per_cell"], 0)
        self.assertGreater(config["min_obstacle_height"], config["brick_height"])
        self.assertEqual("target_sweep", config["brick_collision_owner"])
        self.assertEqual("aerially_observed_geometric_free", config["free_semantics"])
        self.assertFalse(config["ray_carving_enabled"])
        for key in (
            "cloud_max_age",
            "future_tolerance",
            "tf_timeout",
            "evidence_window",
            "max_map_age",
            "task_center_reset_distance",
        ):
            self.assertGreater(float(config[key]), 0.0)

    def test_multiview_is_opt_in_and_keeps_frozen_default_window(self):
        default = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
        self.assertAlmostEqual(0.60, float(default["evidence_window"]))
        self.assertNotIn("multi_view_mode", default)
        self.assertNotIn("preserve_unexpired_evidence_on_stale", default)

        self.assertTrue(MULTIVIEW_CONFIG.is_file())
        overlay = yaml.safe_load(MULTIVIEW_CONFIG.read_text(encoding="utf-8"))
        self.assertTrue(overlay["multi_view_mode"])
        self.assertEqual("/m1/viewpoint_state", overlay["viewpoint_state_topic"])
        self.assertAlmostEqual(120.0, float(overlay["evidence_window"]))
        self.assertAlmostEqual(0.60, float(overlay["plane_evidence_window"]))
        self.assertLess(
            float(overlay["plane_evidence_window"]),
            float(overlay["evidence_window"]),
        )
        self.assertTrue(overlay["preserve_unexpired_evidence_on_stale"])
        self.assertTrue(overlay["lock_task_center_after_first_evidence"])

    def test_mapper_gates_clouds_by_settled_view_before_decoding(self):
        source = NODE.read_text(encoding="utf-8")
        lifecycle_source = (
            PACKAGE_ROOT / "src" / "aerial_traversability" / "multiview.py"
        ).read_text(encoding="utf-8")
        for token in (
            "MultiViewEvidenceLifecycle",
            "multi_view_mode",
            "viewpoint_state_topic",
            "_viewpoint_state_callback",
            "self.multiview.acceptance()",
            "self.multiview.record_accepted_frame()",
        ):
            self.assertIn(token, source)
        self.assertIn("VIEW_NOT_SAMPLING", lifecycle_source)
        cloud_callback = source.split("def _cloud_callback", 1)[1].split(
            "def _publish_map", 1
        )[0]
        self.assertLess(
            cloud_callback.index("self.multiview.acceptance()"),
            cloud_callback.index("self._cloud_xyz(message)"),
        )

    def test_mapper_resets_all_evidence_and_audits_each_view(self):
        source = NODE.read_text(encoding="utf-8")
        lifecycle_source = (
            PACKAGE_ROOT / "src" / "aerial_traversability" / "multiview.py"
        ).read_text(encoding="utf-8")
        for token in (
            "active_viewpoint",
            "evidence_window",
            "free_without_ground_evidence_count",
            "occupied_override_cell_count",
            "self.multiview.task_reset()",
        ):
            self.assertIn(token, source)
        for token in (
            "mission_generation",
            "evidence_viewpoints",
            "view_frame_counts",
        ):
            self.assertIn(token, lifecycle_source)
        callback = source.split("def _viewpoint_state_callback", 1)[1].split(
            "def _lookup_transform", 1
        )[0]
        for reset in (
            "self.grid.reset()",
            "self.plane_window.reset()",
            "self.last_accepted_stamp = 0.0",
            "self.task_center = None",
            "self.task_center_source = None",
        ):
            self.assertIn(reset, callback)

    def test_multiview_task_center_latches_after_first_evidence(self):
        source = NODE.read_text(encoding="utf-8")
        for token in (
            "lock_task_center_after_first_evidence",
            "self.multiview.evidence_started",
            "TASK_CENTER_UPDATE_IGNORED_ACTIVE_MISSION",
            "task_center_update_ignored_count",
        ):
            self.assertIn(token, source)
        callback = source.split("def _task_center_callback", 1)[1].split(
            "@staticmethod\n    def _cloud_xyz", 1
        )[0]
        latch = callback.index("self.multiview.evidence_started")
        update = callback.index("self.task_center = np.array")
        self.assertLess(latch, update)
        self.assertNotIn("had_task_center and reset and", callback)

    def test_multiview_stale_map_can_hide_without_erasing_unexpired_frames(self):
        source = NODE.read_text(encoding="utf-8")
        self.assertIn("preserve_unexpired_evidence_on_stale", source)
        self.assertIn("clear_evidence", source)
        stale = source.split("def _stale_timer", 1)[1].split(
            "def _publish_status", 1
        )[0]
        self.assertIn("not self.preserve_unexpired_evidence_on_stale", stale)


if __name__ == "__main__":
    unittest.main()
