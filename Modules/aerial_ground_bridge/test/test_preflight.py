#!/usr/bin/env python3

import pathlib
import unittest
from dataclasses import replace

from aerial_ground_bridge.preflight import (
    PreflightError,
    check_initial_geometry,
    check_optical_visibility,
    load_scenario,
    point_to_segment_distance_xy,
)


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class PreflightTest(unittest.TestCase):
    def setUp(self):
        self.scenario = load_scenario(
            PACKAGE / "config" / "m2_step2_scenario.yaml")

    def test_single_scenario_has_safe_translated_center_low_geometry(self):
        self.assertEqual("front_clear_3m", self.scenario.scenario_id)
        self.assertEqual((3.0, 0.0, 0.0265), self.scenario.brick_pose[:3])
        self.assertEqual((0.0, 0.0, 0.36), self.scenario.bunker_pose[:3])
        self.assertEqual((1.3, -1.5, 0.15), self.scenario.p450_initial[:3])
        self.assertEqual((1.3, 0.0, 1.26), self.scenario.viewpoint[:3])
        self.assertEqual((0.0, 1.5, 1.05), self.scenario.viewpoint_command[:3])
        result = check_initial_geometry(
            self.scenario,
            self.scenario.bunker_pose,
            self.scenario.brick_pose,
            self.scenario.p450_initial,
        )
        self.assertGreater(result["bunker_brick_xy"], 2.9)
        self.assertGreater(result["p450_path_bunker_xy"], 1.2)

    def test_geometry_rejects_model_overlap_and_unsafe_flight_path(self):
        overlapping_brick = (0.2, 0.0, 0.0265, 0.0)
        with self.assertRaisesRegex(PreflightError, "BUNKER_BRICK_CLEARANCE"):
            check_initial_geometry(
                replace(self.scenario, brick_pose=overlapping_brick),
                self.scenario.bunker_pose,
                overlapping_brick,
                self.scenario.p450_initial,
            )
        with self.assertRaisesRegex(PreflightError, "P450_PATH_CLEARANCE"):
            unsafe = (-1.3, 0.0, 0.15, 0.0)
            check_initial_geometry(
                replace(self.scenario, p450_initial=unsafe),
                self.scenario.bunker_pose,
                self.scenario.brick_pose,
                unsafe,
            )

    def test_point_to_segment_distance_clamps_to_endpoints(self):
        self.assertAlmostEqual(1.0, point_to_segment_distance_xy(
            (0.0, 1.0), (-1.0, 0.0), (1.0, 0.0)))
        self.assertAlmostEqual(1.0, point_to_segment_distance_xy(
            (2.0, 0.0), (0.0, 0.0), (1.0, 0.0)))

    def test_visibility_accepts_inside_image_positive_depth(self):
        result = check_optical_visibility(
            point_optical=(0.0, 0.0, 1.7),
            camera_k=(500.0, 0.0, 320.0,
                      0.0, 500.0, 240.0,
                      0.0, 0.0, 1.0),
            width=640,
            height=480,
            margin=40,
            min_depth=0.25,
            max_depth=8.0,
        )
        self.assertAlmostEqual(320.0, result["u"])
        self.assertAlmostEqual(240.0, result["v"])
        self.assertAlmostEqual(1.7, result["depth"])

    def test_visibility_rejects_behind_depth_range_or_border(self):
        cases = (
            ((0.0, 0.0, -1.0), "NONPOSITIVE_DEPTH"),
            ((0.0, 0.0, 9.0), "DEPTH_OUT_OF_RANGE"),
            ((1.0, 0.0, 1.0), "OUTSIDE_IMAGE_MARGIN"),
        )
        for point, reason in cases:
            with self.subTest(reason=reason), self.assertRaisesRegex(
                    PreflightError, reason):
                check_optical_visibility(
                    point, (500.0, 0.0, 320.0,
                            0.0, 500.0, 240.0,
                            0.0, 0.0, 1.0),
                    640, 480, 40, 0.25, 8.0)

    def test_border_rejection_preserves_projection_for_geometry_audit(self):
        with self.assertRaises(PreflightError) as context:
            check_optical_visibility(
                (1.0, 0.0, 1.0),
                (500.0, 0.0, 320.0,
                 0.0, 500.0, 240.0,
                 0.0, 0.0, 1.0),
                640, 480, 40, 0.25, 8.0)
        self.assertEqual(
            "OUTSIDE_IMAGE_MARGIN:u=820.000,v=240.000,depth=1.000",
            str(context.exception))

    def test_runtime_preflight_source_does_not_project_brick_truth_after_start(self):
        source = (PACKAGE / "scripts/shared_world_preflight_gate.py").read_text(
            encoding="utf-8")
        runtime = source.split("def _release_sampling", 1)[1].split(
            "def _raw_state_cb", 1)[0]
        self.assertNotIn("_brick_in_optical_frame", source)
        self.assertNotIn("check_optical_visibility", source)
        self.assertNotIn("model_names[\"brick\"]", runtime)
        self.assertIn("/baseline/brick_stability/mark_t0", source)
        coordinate = source.split("def _coordinate_start", 1)[1].split(
            "def _release_sampling", 1)[0]
        self.assertLess(coordinate.index("mark_t0"),
                        coordinate.index("start_mission"))


if __name__ == "__main__":
    unittest.main()
