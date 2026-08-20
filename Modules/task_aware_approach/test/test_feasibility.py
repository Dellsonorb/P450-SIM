#!/usr/bin/env python3
from dataclasses import replace
import math
import unittest

from task_aware_approach.model import ApproachCandidate, MeasurementKey
from task_aware_approach.aerial_evidence import AerialEvidence

try:
    from task_aware_approach.feasibility import (
        CandidateEvidence,
        InvalidEvidence,
        ManipulationMetrics,
        ObservabilityMetrics,
        ScoringWeights,
        evaluate_candidate,
        interpolate_plan_path,
        manipulation_metrics,
        observability_metrics,
        select_candidate,
        validate_costmap_metadata,
        validate_optional_path_frame,
        validate_plan_geometry,
        validate_planar_transform,
        validate_snapshot_time,
    )
    FEASIBILITY_IMPORT_ERROR = None
except ImportError as error:
    FEASIBILITY_IMPORT_ERROR = error


def candidate(identifier="candidate", x=0.0, y=0.0, yaw=0.0, priority=0):
    return ApproachCandidate(
        identifier=identifier,
        x=x,
        y=y,
        yaw=yaw,
        work_distance=0.67,
        heading_source="brick_radial",
        priority=priority,
        source_key=MeasurementKey(10, 20, 3),
    )


class FeasibilityTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(
            FEASIBILITY_IMPORT_ERROR,
            "feasibility core is not implemented: {}".format(
                FEASIBILITY_IMPORT_ERROR),
        )
        self.brick = (0.82, 0.0, 0.0)
        self.manipulation = manipulation_metrics(
            candidate(), self.brick, arm_offset=(0.15, 0.0),
            reach_min=0.64, reach_max=0.88, lateral_limit=0.12,
            position_uncertainty=0.005,
        )
        self.observability = observability_metrics(
            candidate(), self.brick, x_bounds=(0.75, 0.86),
            lateral_limit=0.09, position_uncertainty=0.005,
        )
        self.good = CandidateEvidence(
            candidate=candidate(),
            footprint_clear=True,
            footprint_reason="CLEAR",
            plan_available=True,
            path_length=1.2,
            initial_turn=0.2,
            target_sweep_clear=True,
            target_sweep_reason="CLEAR",
            manipulation=self.manipulation,
            observability=self.observability,
        )
        self.weights = ScoringWeights(0.45, 0.15, 0.25, 0.15)

    @staticmethod
    def aerial(hard_reject=False, adjustment=-0.03):
        return AerialEvidence(
            state="REJECTED" if hard_reject else "VALID",
            reason="AERIAL_OCCUPIED" if hard_reject else "AERIAL_CLEAR",
            hard_reject=hard_reject,
            occupied_cell_count=1 if hard_reject else 0,
            free_cell_count=7 if hard_reject else 8,
            unknown_cell_count=2,
            outside_cell_count=0,
            occupied_ratio=0.1 if hard_reject else 0.0,
            free_ratio=0.7 if hard_reject else 0.8,
            unknown_ratio=0.2,
            path_pose_count=12,
            unique_cell_count=10,
            target_excluded_cell_count=0,
            self_excluded_cell_count=0,
            map_stamp_ns=10_000_000_000,
            map_frame="world",
            task_center_error=0.01,
            transform_stamp_ns=10_000_000_000,
            aerial_adjustment=None if hard_reject else adjustment,
        )

    def test_nominal_candidate_is_inside_robust_manipulation_and_refine_envelopes(self):
        self.assertTrue(self.manipulation.reachable)
        self.assertAlmostEqual(0.67, self.manipulation.reach, places=7)
        self.assertAlmostEqual(0.0, self.manipulation.lateral, places=7)
        self.assertGreater(self.manipulation.reach_margin, 0.0)
        self.assertTrue(self.observability.observable)
        self.assertAlmostEqual(0.82, self.observability.forward, places=7)
        self.assertGreater(self.observability.minimum_margin, 0.0)

    def test_uncertainty_expansion_rejects_borderline_reach_and_observability(self):
        manipulation = manipulation_metrics(
            candidate(), self.brick, arm_offset=(0.15, 0.0),
            reach_min=0.64, reach_max=0.88, lateral_limit=0.12,
            position_uncertainty=0.04,
        )
        observability = observability_metrics(
            candidate(), self.brick, x_bounds=(0.75, 0.86),
            lateral_limit=0.09, position_uncertainty=0.05,
        )
        self.assertFalse(manipulation.reachable)
        self.assertFalse(observability.observable)

    def test_each_hard_gate_has_a_stable_rejection_reason(self):
        cases = (
            (replace(self.good, navigation_supported=False,
                     navigation_reason="DWA_LATERAL_BEARING"),
             "NAVIGATION_HEADING_UNSUPPORTED"),
            (replace(self.good, footprint_clear=False,
                     footprint_reason="LETHAL_CELL"), "FOOTPRINT_COLLISION"),
            (replace(self.good, plan_available=False), "NO_GLOBAL_PLAN"),
            (replace(self.good, target_sweep_clear=False,
                     target_sweep_reason="TARGET_SWEEP_COLLISION"),
             "TARGET_SWEEP_COLLISION"),
            (replace(self.good, manipulation=replace(
                self.manipulation, reachable=False)),
             "MANIPULATION_UNREACHABLE"),
            (replace(self.good, observability=replace(
                self.observability, observable=False)),
             "REFINE_NOT_OBSERVABLE"),
        )
        for evidence, reason in cases:
            with self.subTest(reason=reason):
                result = evaluate_candidate(evidence, self.weights, 5.0)
                self.assertFalse(result.feasible)
                self.assertIn(reason, result.rejection_reasons)
                self.assertIsNone(result.score)

    def test_missing_or_nonfinite_evidence_fails_closed(self):
        missing = evaluate_candidate(
            replace(self.good, manipulation=None), self.weights, 5.0)
        self.assertFalse(missing.feasible)
        self.assertEqual(("EVIDENCE_MISSING",), missing.rejection_reasons)

        with self.assertRaises(InvalidEvidence):
            evaluate_candidate(
                replace(self.good, path_length=math.nan), self.weights, 5.0)
        with self.assertRaises(InvalidEvidence):
            ScoringWeights(0.5, 0.2, 0.2, 0.2)
        with self.assertRaises(InvalidEvidence):
            evaluate_candidate(
                replace(self.good, manipulation="trusted"),
                self.weights, 5.0)

    def test_early_hard_rejection_does_not_require_fabricated_later_evidence(self):
        early = CandidateEvidence(
            candidate=candidate("unsupported"),
            footprint_clear=None,
            footprint_reason="NOT_CHECKED",
            plan_available=None,
            path_length=None,
            initial_turn=None,
            target_sweep_clear=None,
            target_sweep_reason="NOT_CHECKED",
            manipulation=None,
            observability=None,
            navigation_supported=False,
            navigation_reason="DWA_LATERAL_BEARING",
        )
        result = evaluate_candidate(early, self.weights, 5.0)
        self.assertFalse(result.feasible)
        self.assertIn("NAVIGATION_HEADING_UNSUPPORTED", result.rejection_reasons)
        self.assertIn("EVIDENCE_MISSING", result.rejection_reasons)
        self.assertIsNone(result.score)

    def test_soft_score_ranks_only_feasible_candidates(self):
        first = replace(
            self.good,
            candidate=candidate("short_but_bad_wrist", priority=0),
            path_length=1.2,
            manipulation=replace(self.manipulation, conditioning_cost=0.9),
        )
        second = replace(
            self.good,
            candidate=candidate("task_conditioned", priority=1),
            path_length=1.4,
            manipulation=replace(self.manipulation, conditioning_cost=0.1),
        )
        blocked = replace(
            self.good,
            candidate=candidate("short_blocked", priority=2),
            path_length=0.2,
            footprint_clear=False,
            footprint_reason="LETHAL_CELL",
        )

        selection = select_candidate(
            (first, second, blocked), self.weights, path_length_scale=5.0)

        self.assertEqual("SELECTED", selection.state)
        self.assertEqual("task_conditioned", selection.selected.candidate.identifier)
        blocked_result = next(item for item in selection.evaluated
                              if item.candidate.identifier == "short_blocked")
        self.assertFalse(blocked_result.feasible)
        self.assertIsNone(blocked_result.score)

    def test_legacy_base_score_and_four_components_are_unchanged(self):
        legacy = evaluate_candidate(self.good, self.weights, 5.0)
        self.assertTrue(legacy.feasible)
        self.assertEqual(
            {"path", "initial_turn", "manipulation", "observability"},
            set(legacy.score_components),
        )
        self.assertAlmostEqual(legacy.score, legacy.base_score)
        self.assertAlmostEqual(legacy.score, legacy.final_score)
        self.assertEqual(0.0, legacy.aerial_adjustment)

    def test_m5_mode_adds_separate_adjustment_without_changing_base_score(self):
        legacy = evaluate_candidate(self.good, self.weights, 5.0)
        augmented = evaluate_candidate(
            replace(self.good, aerial=self.aerial(adjustment=-0.03)),
            self.weights, 5.0, require_aerial=True)
        self.assertTrue(augmented.feasible)
        self.assertAlmostEqual(legacy.score, augmented.base_score)
        self.assertAlmostEqual(-0.03, augmented.aerial_adjustment)
        self.assertAlmostEqual(legacy.score - 0.03, augmented.final_score)
        self.assertAlmostEqual(augmented.final_score, augmented.score)
        self.assertEqual(legacy.score_components, augmented.score_components)

    def test_aerial_occupied_is_hard_reject_and_reward_cannot_offset_it(self):
        result = evaluate_candidate(
            replace(self.good, aerial=self.aerial(hard_reject=True)),
            self.weights, 5.0, require_aerial=True)
        self.assertFalse(result.feasible)
        self.assertEqual(("AERIAL_OCCUPIED",), result.rejection_reasons)
        self.assertIsNone(result.score)
        self.assertIsNone(result.base_score)
        self.assertIsNone(result.aerial_adjustment)

    def test_m5_mode_requires_aerial_only_after_ground_gates_pass(self):
        missing = evaluate_candidate(
            self.good, self.weights, 5.0, require_aerial=True)
        self.assertFalse(missing.feasible)
        self.assertEqual(("AERIAL_EVIDENCE_MISSING",), missing.rejection_reasons)

        ground_rejected = evaluate_candidate(
            replace(self.good, plan_available=False),
            self.weights, 5.0, require_aerial=True)
        self.assertFalse(ground_rejected.feasible)
        self.assertEqual(("NO_GLOBAL_PLAN",), ground_rejected.rejection_reasons)

    def test_aerial_adjustment_changes_only_feasible_ranking(self):
        first = replace(
            self.good,
            candidate=candidate("unknown_direct", priority=0),
            aerial=self.aerial(adjustment=0.10),
        )
        second = replace(
            self.good,
            candidate=candidate("observed_side", priority=1),
            path_length=self.good.path_length + 0.10,
            aerial=self.aerial(adjustment=-0.05),
        )
        selection = select_candidate(
            (first, second), self.weights, 5.0, require_aerial=True)
        self.assertEqual("observed_side", selection.selected.candidate.identifier)

    def test_zero_feasible_candidates_returns_explicit_safe_rejection(self):
        selection = select_candidate((replace(
            self.good, plan_available=False),), self.weights, 5.0)
        self.assertEqual("REJECTED", selection.state)
        self.assertEqual("NO_TASK_FEASIBLE_CANDIDATE", selection.reason)
        self.assertIsNone(selection.selected)

    def test_costmap_metadata_is_bound_to_frame_stamp_and_axis_aligned_origin(self):
        validate_costmap_metadata(
            "odom", "odom", 10.0, 10.2, 0.0,
            (0.0, 0.0, 0.0, 1.0), 1.0, 0.05, 1e-6)
        invalid = (
            ("map", "odom", 10.0, 10.2, 0.0, (0, 0, 0, 1)),
            ("odom", "odom", 0.0, 10.2, 0.0, (0, 0, 0, 1)),
            ("odom", "odom", 8.0, 10.2, 0.0, (0, 0, 0, 1)),
            ("odom", "odom", 10.3, 10.2, 0.0, (0, 0, 0, 1)),
            ("odom", "odom", 10.0, 10.2, 0.0,
             (0, 0, math.sin(0.1), math.cos(0.1))),
        )
        for frame, target, stamp, now, origin_z, quaternion in invalid:
            with self.subTest(frame=frame, stamp=stamp, quaternion=quaternion), \
                    self.assertRaises(InvalidEvidence):
                validate_costmap_metadata(
                    frame, target, stamp, now, origin_z, quaternion,
                    1.0, 0.05, 1e-6)

    def test_snapshot_header_age_is_rechecked_at_use_time(self):
        validate_snapshot_time(10.0, 10.9, 1.0, 0.05, "costmap")
        with self.assertRaises(InvalidEvidence):
            validate_snapshot_time(10.0, 11.1, 1.0, 0.05, "costmap")

    def test_planning_transform_requires_fresh_finite_planar_tf(self):
        yaw = validate_planar_transform(
            (1.0, 2.0, 0.0), (0.0, 0.0, 0.0, 1.0),
            10.0, 10.2, 0.5, 0.05, 1e-6)
        self.assertAlmostEqual(0.0, yaw)
        with self.assertRaises(InvalidEvidence):
            validate_planar_transform(
                (1.0, 2.0, 0.0), (0.2, 0.0, 0.0, 0.98),
                10.0, 10.2, 0.5, 0.05, 1e-6)
        with self.assertRaises(InvalidEvidence):
            validate_planar_transform(
                (1.0, 2.0, 0.0), (0.0, 0.0, 0.0, 1.0),
                9.0, 10.2, 0.5, 0.05, 1e-6)

    def test_plan_geometry_rejects_partial_or_invalid_paths_and_adds_exact_endpoints(self):
        path = validate_plan_geometry(
            ((0.02, 0.0, 0.0), (0.8, 0.0, 0.05), (1.02, 0.0, 0.1)),
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.1),
            0.10, 0.10, 0.20)
        self.assertEqual((0.0, 0.0, 0.0), path[0])
        self.assertEqual((1.0, 0.0, 0.1), path[-1])
        for invalid in (
                ((0.5, 0.0, 0.0), (1.0, 0.0, 0.1)),
                ((0.0, 0.0, 0.0), (0.7, 0.0, 0.1)),
                ((0.0, 0.0, 0.0), (1.0, 0.0, 1.0)),
                ((0.0, 0.0, 0.0), (math.nan, 0.0, 0.1)),
        ):
            with self.subTest(path=invalid), self.assertRaises(InvalidEvidence):
                validate_plan_geometry(
                    invalid, (0.0, 0.0, 0.0), (1.0, 0.0, 0.1),
                    0.10, 0.10, 0.20)

    def test_move_base_empty_path_header_uses_strict_pose_frames(self):
        self.assertEqual("odom", validate_optional_path_frame("", "odom"))
        self.assertEqual("odom", validate_optional_path_frame("/odom", "odom"))
        with self.assertRaises(InvalidEvidence):
            validate_optional_path_frame("map", "odom")

    def test_interpolated_plan_covers_unplanned_terminal_translation_and_yaw(self):
        path = interpolate_plan_path(
            ((0.0, 0.0, 0.0), (0.04, 0.0, math.pi / 4.0)),
            linear_step=0.02, angular_step=math.pi / 8.0)
        self.assertEqual((0.0, 0.0, 0.0), path[0])
        self.assertEqual((0.04, 0.0, math.pi / 4.0), path[-1])
        self.assertGreaterEqual(len(path), 3)
        self.assertTrue(all(
            math.hypot(right[0] - left[0], right[1] - left[1]) <= 0.020001
            for left, right in zip(path[:-1], path[1:])))
        self.assertTrue(all(
            abs((right[2] - left[2] + math.pi) % (2.0 * math.pi) - math.pi)
            <= math.pi / 8.0 + 1e-6
            for left, right in zip(path[:-1], path[1:])))


if __name__ == "__main__":
    unittest.main()
