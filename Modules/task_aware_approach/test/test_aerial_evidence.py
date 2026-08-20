#!/usr/bin/env python3
import math
import unittest
from dataclasses import replace

try:
    from task_aware_approach.aerial_evidence import (
        AerialEvidenceEvaluator,
        AerialGridMessage,
        AerialSnapshotError,
        ExactAerialPairCache,
        PlanarTransform,
        validate_snapshot,
    )
    IMPORT_ERROR = None
except ImportError as error:
    IMPORT_ERROR = error


NSEC = 1_000_000_000


def grid(stamp_ns=10 * NSEC, values=None, frame="world"):
    return AerialGridMessage(
        stamp_ns=stamp_ns,
        frame_id=frame,
        width=4,
        height=4,
        resolution=0.5,
        origin_x=-1.0,
        origin_y=-1.0,
        origin_z=0.0,
        origin_quaternion=(0.0, 0.0, 0.0, 1.0),
        data=tuple([-1] * 16 if values is None else values),
    )


def status(stamp_ns=10 * NSEC, center=(0.0, 0.0, 0.0), **updates):
    payload = {
        "state": "VALID",
        "reason": "COLUMN_EVIDENCE_UPDATED",
        "source_stamp": stamp_ns / float(NSEC),
        "world_frame": "world",
        "task_center": list(center),
        "map_origin": [-1.0, -1.0],
        "map_width": 4,
        "map_height": 4,
        "map_resolution": 0.5,
        "free_semantics": "aerially_observed_geometric_free",
        "ray_carving_enabled": False,
    }
    payload.update(updates)
    return payload


def snapshot(message=None, payload=None, now_ns=10_200_000_000,
             map_received_ns=10_050_000_000,
             status_received_ns=10_060_000_000,
             expected_task_center=(0.0, 0.0)):
    return validate_snapshot(
        grid() if message is None else message,
        status() if payload is None else payload,
        now_ns=now_ns,
        map_received_ns=map_received_ns,
        status_received_ns=status_received_ns,
        expected_frame="world",
        max_age_ns=500_000_000,
        future_tolerance_ns=50_000_000,
        expected_task_center_xy=expected_task_center,
        task_center_tolerance=0.25,
        map_center_tolerance=1e-6,
        planarity_tolerance=1e-6,
    )


class AerialSnapshotValidationTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(
            IMPORT_ERROR,
            "aerial evidence core is not implemented: {}".format(IMPORT_ERROR),
        )

    def assert_reason(self, reason, message=None, payload=None, **kwargs):
        with self.assertRaises(AerialSnapshotError) as raised:
            snapshot(message=message, payload=payload, **kwargs)
        self.assertEqual(reason, raised.exception.reason)

    def test_accepts_exact_pair_and_records_map_task_metadata(self):
        result = snapshot()
        self.assertEqual(10 * NSEC, result.stamp_ns)
        self.assertEqual("world", result.frame_id)
        self.assertTrue(result.pair_key_exact)
        self.assertEqual(result.stamp_ns, result.status_stamp_ns)
        self.assertEqual((0.0, 0.0), result.task_center_xy)
        self.assertEqual(0.0, result.task_center_error)
        self.assertEqual((-1, -1, -1, -1), result.data[:4])

    def test_source_stamp_must_match_map_at_integer_nanosecond_precision(self):
        self.assert_reason(
            "AERIAL_PAIR_KEY_MISMATCH",
            payload=status(stamp_ns=10 * NSEC + 1),
        )

    def test_status_semantics_and_frame_fail_closed(self):
        cases = (
            ("AERIAL_STATUS_INVALID", status(state="STALE")),
            ("AERIAL_FRAME_INVALID", status(world_frame="map")),
            ("AERIAL_FREE_SEMANTICS_INVALID", status(free_semantics="ray_free")),
            ("AERIAL_RAY_CARVING_FORBIDDEN", status(ray_carving_enabled=True)),
        )
        for reason, payload in cases:
            with self.subTest(reason=reason):
                self.assert_reason(reason, payload=payload)

    def test_grid_metadata_and_values_fail_closed(self):
        yaw = 0.01
        cases = (
            ("AERIAL_FRAME_INVALID", replace(grid(), frame_id="map")),
            ("AERIAL_GRID_INVALID", replace(grid(), width=0)),
            ("AERIAL_GRID_INVALID", replace(grid(), data=(-1,) * 15)),
            ("AERIAL_GRID_INVALID", replace(grid(), data=(-1,) * 15 + (50,))),
            ("AERIAL_GRID_INVALID", replace(grid(), data=(-1,) * 15 + (0.5,))),
            ("AERIAL_MAP_ORIGIN_INVALID", replace(grid(), origin_z=0.1)),
            ("AERIAL_MAP_ORIGIN_INVALID", replace(
                grid(), origin_quaternion=(0.0, 0.0,
                                           math.sin(yaw / 2.0),
                                           math.cos(yaw / 2.0)))),
        )
        for reason, message in cases:
            with self.subTest(reason=reason, message=message):
                self.assert_reason(reason, message=message)

    def test_map_metadata_and_brick_task_center_are_both_bound(self):
        self.assert_reason(
            "AERIAL_MAP_CENTER_MISMATCH",
            payload=status(map_origin=[-0.9, -1.0]))
        self.assert_reason(
            "AERIAL_TASK_CENTER_MISMATCH", expected_task_center=(0.26, 0.0))

    def test_accepts_mapper_publish_race_when_grid_metadata_and_task_agree(self):
        result = snapshot(payload=status(center=(0.001, -0.001, 0.0)))
        self.assertLess(result.task_center_error, 0.01)

    def test_measurement_and_receipt_age_are_rechecked_at_use_time(self):
        self.assert_reason("AERIAL_MAP_STALE", now_ns=10_600_000_000)
        self.assert_reason(
            "AERIAL_MAP_STALE", now_ns=10_540_000_000,
            map_received_ns=9_900_000_000)
        self.assert_reason(
            "AERIAL_MAP_FUTURE", message=grid(stamp_ns=10_300_000_000),
            payload=status(stamp_ns=10_300_000_000))

    def test_nonfinite_json_and_missing_tf_task_center_fail_closed(self):
        self.assert_reason(
            "AERIAL_STATUS_INVALID", payload=status(source_stamp=float("nan")))
        self.assert_reason(
            "AERIAL_TASK_CENTER_INVALID", payload=status(center=(0.0, float("inf"), 0.0)))
        self.assert_reason(
            "AERIAL_TF_MISSING", expected_task_center=None)

    def test_cache_pairs_only_exact_keys_and_is_bounded(self):
        cache = ExactAerialPairCache(capacity=2)
        cache.put_map(10, "map10", 100)
        cache.put_status(11, "status11", 101)
        self.assertIsNone(cache.newest_pair())
        cache.put_status(10, "status10", 102)
        self.assertEqual((10, "map10", 100, "status10", 102),
                         cache.newest_pair())
        cache.put_map(12, "map12", 103)
        cache.put_status(12, "status12", 104)
        cache.put_map(13, "map13", 105)
        cache.put_status(13, "status13", 106)
        self.assertEqual((13, "map13", 105, "status13", 106),
                         cache.newest_pair())
        self.assertLessEqual(cache.map_count, 2)
        self.assertLessEqual(cache.status_count, 2)


class AerialEvidenceEvaluatorTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNone(IMPORT_ERROR)
        self.footprint = ((-0.30, -0.20), (-0.30, 0.20),
                          (0.40, 0.20), (0.40, -0.20))
        self.evaluator = AerialEvidenceEvaluator(
            free_reward=0.05, unknown_penalty=0.10)

    def evaluate(self, message=None, path=((0.0, 0.0, 0.0),),
                 transform=None, target_pose=(10.0, 10.0, 0.0),
                 self_footprint=None):
        snap = snapshot(message=grid(values=[0] * 16)
                        if message is None else message)
        return self.evaluator.evaluate(
            snap,
            path=path,
            padded_footprint=self.footprint,
            planar_transform=PlanarTransform(0.0, 0.0, 0.0)
            if transform is None else transform,
            linear_step=0.10,
            angular_step=math.radians(5.0),
            task_center_error=snap.task_center_error,
            transform_stamp_ns=snap.stamp_ns,
            target_pose=target_pose,
            target_size=(0.24, 0.115),
            self_footprint=self_footprint,
        )

    def test_free_full_footprint_path_has_bounded_positive_evidence(self):
        result = self.evaluate(path=((-0.5, 0.0, 0.0), (0.5, 0.0, 0.0)))
        self.assertFalse(result.hard_reject)
        self.assertEqual("AERIAL_CLEAR", result.reason)
        self.assertGreater(result.path_pose_count, 2)
        self.assertGreater(result.unique_cell_count, 2)
        self.assertTrue(result.pair_key_exact)
        self.assertEqual(result.map_stamp_ns, result.status_stamp_ns)
        self.assertEqual(result.unique_cell_count, result.free_cell_count)
        self.assertAlmostEqual(1.0, result.free_ratio)
        self.assertAlmostEqual(-0.05, result.aerial_adjustment)

    def test_any_occupied_intersection_is_an_unscored_hard_reject(self):
        values = [0] * 16
        values[2 * 4 + 2] = 100
        result = self.evaluate(
            message=grid(values=values),
            path=((0.0, 0.0, 0.0),),
        )
        self.assertTrue(result.hard_reject)
        self.assertEqual("AERIAL_OCCUPIED", result.reason)
        self.assertGreater(result.occupied_cell_count, 0)
        self.assertIsNone(result.aerial_adjustment)

    def test_known_brick_cells_are_excluded_but_other_obstacles_remain_hard(self):
        values = [0] * 16
        values[2 * 4 + 2] = 100
        target_only = self.evaluate(
            message=grid(values=values),
            target_pose=(0.1, 0.1, 0.0),
        )
        self.assertFalse(target_only.hard_reject)
        self.assertEqual(0, target_only.occupied_cell_count)
        self.assertGreater(target_only.target_excluded_cell_count, 0)

        values[1 * 4 + 2] = 100
        with_obstacle = self.evaluate(
            message=grid(values=values),
            target_pose=(0.1, 0.1, 0.0),
        )
        self.assertTrue(with_obstacle.hard_reject)

    def test_current_robot_self_cells_are_excluded_but_later_path_is_not(self):
        values = [0] * 16
        values[2 * 4 + 2] = 100
        body = ((-0.2, -0.2), (-0.2, 0.2),
                (0.2, 0.2), (0.2, -0.2))
        self_only = self.evaluate(
            message=grid(values=values),
            path=((0.0, 0.0, 0.0), (0.3, 0.0, 0.0)),
            self_footprint=body)
        self.assertFalse(self_only.hard_reject)
        self.assertGreater(self_only.self_excluded_cell_count, 0)

        values[3 * 4 + 3] = 100
        later_obstacle = self.evaluate(
            message=grid(values=values),
            path=((0.0, 0.0, 0.0), (0.8, 0.8, 0.0)),
            self_footprint=body,
        )
        self.assertTrue(later_obstacle.hard_reject)

    def test_unknown_and_outside_are_bounded_penalties_not_hard_rejects(self):
        result = self.evaluate(
            message=grid(values=[-1] * 16),
            path=((0.7, 0.0, 0.0), (1.4, 0.0, 0.0)),
        )
        self.assertFalse(result.hard_reject)
        self.assertEqual(0, result.occupied_cell_count)
        self.assertGreater(result.unknown_cell_count, 0)
        self.assertGreater(result.outside_cell_count, 0)
        self.assertAlmostEqual(0.10, result.aerial_adjustment)

    def test_transform_and_rotation_move_the_real_asymmetric_footprint(self):
        values = [0] * 16
        values[3 * 4 + 3] = 100
        clear = self.evaluate(message=grid(values=values))
        transformed = self.evaluate(
            message=grid(values=values),
            transform=PlanarTransform(0.8, 0.8, math.pi / 2.0),
        )
        self.assertFalse(clear.hard_reject)
        self.assertTrue(transformed.hard_reject)

    def test_polygon_edge_contact_is_conservatively_included(self):
        values = [0] * 16
        values[2 * 4 + 2] = 100
        tiny = ((-0.25, -0.25), (-0.25, 0.0),
                (0.0, 0.0), (0.0, -0.25))
        result = self.evaluator.evaluate(
            snapshot(message=grid(values=values)),
            path=((0.5, 0.5, 0.0),),
            padded_footprint=tiny,
            planar_transform=PlanarTransform(0.0, 0.0, 0.0),
            linear_step=0.1,
            angular_step=0.1,
            task_center_error=0.0,
            transform_stamp_ns=10 * NSEC,
            target_pose=(10.0, 10.0, 0.0),
            target_size=(0.24, 0.115),
        )
        self.assertTrue(result.hard_reject)

    def test_nonfinite_path_transform_and_invalid_footprint_fail_closed(self):
        snap = snapshot(message=grid(values=[0] * 16))
        cases = (
            (((math.nan, 0.0, 0.0),), self.footprint,
             PlanarTransform(0.0, 0.0, 0.0)),
            (((0.0, 0.0, 0.0),), ((0.0, 0.0), (1.0, 0.0)),
             PlanarTransform(0.0, 0.0, 0.0)),
        )
        for path, footprint, transform in cases:
            with self.subTest(path=path), self.assertRaises(AerialSnapshotError):
                self.evaluator.evaluate(
                    snap, path, footprint, transform, 0.1, 0.1, 0.0,
                    snap.stamp_ns, (10.0, 10.0, 0.0), (0.24, 0.115))
        with self.assertRaises((ValueError, AerialSnapshotError)):
            PlanarTransform(float("inf"), 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
