#!/usr/bin/env python3
import math
import pathlib
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from system_baseline_freeze.startup_stow import (  # noqa: E402
    JointSettleWindow,
    PositionSpanSettleWindow,
    bounded_motion_duration,
    merge_allowed_collision_pairs,
    validate_gripper_preopen_start,
    validate_initial_joint_positions,
    validate_planned_trajectory,
)


class _Duration:
    def __init__(self, seconds):
        self.seconds = seconds

    def to_sec(self):
        return self.seconds


class _Point:
    def __init__(self, positions, seconds):
        self.positions = positions
        self.time_from_start = _Duration(seconds)


class _Trajectory:
    def __init__(self, names, endpoint, duration=4.0):
        self.joint_names = names
        self.points = [_Point(endpoint, duration)]


class StartupStowTest(unittest.TestCase):
    JOINTS = ["j{}".format(index) for index in range(6)]
    TARGET = [0.0, -0.5, 1.0, 0.0, 1.0, 0.0]

    def test_planned_trajectory_requires_exact_joint_contract_and_endpoint(self):
        trajectory = _Trajectory(self.JOINTS, self.TARGET)
        result, reason, duration = validate_planned_trajectory(
            trajectory, self.JOINTS, self.TARGET, 0.01)
        self.assertIs(trajectory, result)
        self.assertIsNone(reason)
        self.assertEqual(4.0, duration)

        bad = _Trajectory(self.JOINTS, [0.0, -0.5, 1.2, 0.0, 1.0, 0.0])
        result, reason, _duration = validate_planned_trajectory(
            bad, self.JOINTS, self.TARGET, 0.01)
        self.assertIsNone(result)
        self.assertEqual("PLANNED_ENDPOINT_ERROR", reason)

        duplicate = _Trajectory(
            ["j0", "j1", "j2", "j3", "j4", "j4"], self.TARGET)
        result, reason, _duration = validate_planned_trajectory(
            duplicate, self.JOINTS, self.TARGET, 0.01)
        self.assertIsNone(result)
        self.assertEqual("PLANNED_JOINT_CONTRACT_INVALID", reason)

    def test_planned_trajectory_rejects_nonfinite_or_nonpositive_duration(self):
        for endpoint, duration, expected in (
                ([0.0, -0.5, math.nan, 0.0, 1.0, 0.0], 4.0,
                 "PLANNED_ENDPOINT_NONFINITE"),
                (self.TARGET, 0.0, "PLANNED_DURATION_INVALID"),
                (self.TARGET, math.inf, "PLANNED_DURATION_INVALID")):
            result, reason, _duration = validate_planned_trajectory(
                _Trajectory(self.JOINTS, endpoint, duration),
                self.JOINTS, self.TARGET, 0.01)
            self.assertIsNone(result)
            self.assertEqual(expected, reason)

    def test_arrival_requires_fresh_monotonic_continuous_stable_window(self):
        tracker = JointSettleWindow(
            self.JOINTS, self.TARGET, position_tolerance=0.01,
            velocity_tolerance=0.02, stable_duration=0.5,
            max_sample_age=0.2)
        self.assertFalse(tracker.observe(
            10.0, 10.0, self.JOINTS, self.TARGET, [0.0] * 6))
        self.assertFalse(tracker.observe(
            10.3, 10.3, self.JOINTS, self.TARGET, [0.0] * 6))
        self.assertTrue(tracker.observe(
            10.51, 10.51, self.JOINTS, self.TARGET, [0.0] * 6))
        self.assertLessEqual(tracker.max_error, 1e-12)
        self.assertGreaterEqual(tracker.stable_elapsed, 0.5)

        # A moving sample resets the latch; a replayed or stale sample cannot
        # rebuild it.
        self.assertFalse(tracker.observe(
            10.6, 10.6, self.JOINTS, self.TARGET, [0.0, 0.0, 0.1, 0, 0, 0]))
        self.assertFalse(tracker.observe(
            10.7, 10.6, self.JOINTS, self.TARGET, [0.0] * 6))
        self.assertFalse(tracker.observe(
            10.9, 10.5, self.JOINTS, self.TARGET, [0.0] * 6))

    def test_arrival_rejects_missing_and_nonfinite_joint_data(self):
        tracker = JointSettleWindow(
            self.JOINTS, self.TARGET, 0.01, 0.02, 0.5, 0.2)
        self.assertFalse(tracker.observe(
            1.0, 1.0, self.JOINTS[:-1], self.TARGET[:-1], [0.0] * 5))
        values = list(self.TARGET); values[2] = math.inf
        self.assertFalse(tracker.observe(
            1.1, 1.1, self.JOINTS, values, [0.0] * 6))
        self.assertIsNone(tracker.stable_since)

    def test_arrival_audit_identifies_joint_velocity_resets(self):
        tracker = JointSettleWindow(
            self.JOINTS, self.TARGET, 0.01, 0.05, 0.5, 0.2)
        velocities = [0.0] * 6
        velocities[4] = 0.13

        self.assertFalse(tracker.observe(
            2.0, 2.0, self.JOINTS, self.TARGET, velocities))

        self.assertEqual("VELOCITY_LIMIT", tracker.last_rejection_reason)
        self.assertEqual("j4", tracker.last_rejection_joint)
        self.assertAlmostEqual(0.13, tracker.last_velocity_by_joint["j4"])
        self.assertAlmostEqual(0.13, tracker.peak_velocity_by_joint["j4"])
        self.assertEqual(1, tracker.rejection_counts["VELOCITY_LIMIT"])
        self.assertEqual(
            1, tracker.rejection_counts_by_joint["VELOCITY_LIMIT"]["j4"])

        tracker.reset()
        self.assertEqual(0, tracker.sample_count)
        self.assertIsNone(tracker.last_rejection_reason)
        self.assertEqual(
            0, tracker.rejection_counts_by_joint["VELOCITY_LIMIT"]["j4"])

    def test_compatibility_acm_preserves_existing_entries_and_only_adds_pairs(self):
        names = ["arm", "left_finger_pad", "right_finger"]
        values = [
            [True, False, False],
            [False, True, False],
            [False, False, True],
        ]
        merged_names, merged_values, changed = merge_allowed_collision_pairs(
            names, values, [
                ("left_finger_pad", "right_finger"),
                ("right_finger_pad", "left_finger"),
            ])
        self.assertEqual(
            ["arm", "left_finger_pad", "right_finger",
             "right_finger_pad", "left_finger"], merged_names)
        self.assertTrue(merged_values[0][0])
        self.assertFalse(merged_values[0][1])
        for left, right in (
                ("left_finger_pad", "right_finger"),
                ("right_finger_pad", "left_finger")):
            i = merged_names.index(left); j = merged_names.index(right)
            self.assertTrue(merged_values[i][j])
            self.assertTrue(merged_values[j][i])
        self.assertEqual(2, changed)

    def test_compatibility_acm_rejects_malformed_or_broad_matrix(self):
        with self.assertRaises(ValueError):
            merge_allowed_collision_pairs(["a", "b"], [[False]], [("a", "b")])
        with self.assertRaises(ValueError):
            merge_allowed_collision_pairs(
                ["a"], [[False]], [("a", "a")])

    def test_physical_preopen_duration_respects_speed_and_is_bounded(self):
        self.assertAlmostEqual(
            26.0 / 0.8,
            bounded_motion_duration(26.0, 0.0, 0.8, 2.0, 40.0))
        self.assertEqual(
            2.0, bounded_motion_duration(0.2, 0.0, 0.8, 2.0, 40.0))
        with self.assertRaises(ValueError):
            bounded_motion_duration(100.0, 0.0, 0.8, 2.0, 40.0)
        with self.assertRaises(ValueError):
            bounded_motion_duration(math.nan, 0.0, 0.8, 2.0, 40.0)

    def test_preopen_start_must_be_inside_real_ag95_joint_limits(self):
        audit = validate_gripper_preopen_start(
            0.002, 0.0, 0.93, 0.0, 0.005)
        self.assertEqual(0.002, audit["initial_position"])
        self.assertEqual(0.002, audit["command_initial_position"])
        self.assertEqual([0.0, 0.93], audit["joint_limits"])
        self.assertAlmostEqual(0.002, audit["nearest_limit_margin"])
        clamped = validate_gripper_preopen_start(
            -0.0002, 0.0, 0.93, 0.0, 0.005)
        self.assertEqual(-0.0002, clamped["initial_position"])
        self.assertEqual(0.0, clamped["command_initial_position"])
        self.assertAlmostEqual(0.0002, clamped["numerical_clamp"])
        for position in (-0.01, 0.94, math.inf):
            with self.assertRaises(ValueError):
                validate_gripper_preopen_start(
                    position, 0.0, 0.93, 0.0, 0.005)
        with self.assertRaises(ValueError):
            validate_gripper_preopen_start(
                0.1, 0.0, 0.93, 1.0, 0.005)

    def test_controller_capture_requires_fresh_bounded_position_window(self):
        tracker = PositionSpanSettleWindow(
            ["gripper"], position_span_tolerance=0.05,
            stable_duration=0.5, max_sample_age=0.2)
        self.assertFalse(tracker.observe(
            4.0, 4.0, ["gripper"], [13.50]))
        self.assertFalse(tracker.observe(
            4.3, 4.3, ["gripper"], [13.51]))
        self.assertTrue(tracker.observe(
            4.51, 4.51, ["gripper"], [13.49]))
        self.assertGreaterEqual(tracker.stable_elapsed, 0.5)
        self.assertLessEqual(tracker.max_span, 0.05)
        self.assertFalse(tracker.observe(
            4.6, 4.6, ["gripper"], [13.60]))
        self.assertFalse(tracker.observe(
            4.8, 4.6, ["gripper"], [13.60]))

    def test_paused_spawn_initialization_requires_exact_finite_joint_set(self):
        expected = {"arm": 0.7, "gripper": 0.0}
        audit = validate_initial_joint_positions(
            expected, {"arm": 0.704, "gripper": 0.001}, 0.01)
        self.assertEqual(["arm", "gripper"], audit["joint_names"])
        self.assertAlmostEqual(0.004, audit["maximum_error"])
        with self.assertRaises(ValueError):
            validate_initial_joint_positions(
                expected, {"arm": 0.7}, 0.01)
        with self.assertRaises(ValueError):
            validate_initial_joint_positions(
                expected, {"arm": 0.8, "gripper": 0.0}, 0.01)
        with self.assertRaises(ValueError):
            validate_initial_joint_positions(
                expected, {"arm": math.nan, "gripper": 0.0}, 0.01)


if __name__ == "__main__":
    unittest.main()
