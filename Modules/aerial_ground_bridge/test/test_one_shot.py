#!/usr/bin/env python3

import json
import unittest

from aerial_ground_bridge.bridge_core import measurement_key
from aerial_ground_bridge.one_shot import (
    OneShotRelay,
    RelayRejected,
    is_published_bridge_status,
    parse_bridge_publication,
)


class OneShotRelayTest(unittest.TestCase):
    def setUp(self):
        self.relay = OneShotRelay(
            calibration_id="shared_gazebo_world_map_odom_2026-08-16",
            source_frame="world",
            target_frame="odom",
            cache_timeout_ns=200_000_000,
        )
        self.key = measurement_key(10, 100, 7)

    def status(self, key=None, **updates):
        key = key or self.key
        payload = {
            "state": "PUBLISHED",
            "reason": "VALID",
            "measurement_stamp_secs": key.secs,
            "measurement_stamp_nsecs": key.nsecs,
            "source_seq": key.seq,
            "calibration_id": "shared_gazebo_world_map_odom_2026-08-16",
            "source_frame": "world",
            "target_frame": "odom",
        }
        payload.update(updates)
        return json.dumps(payload)

    def test_starts_disarmed_and_clears_prearm_cache_on_arm(self):
        event = self.relay.offer_pose(self.key, "odom", "old", 9_000_000_000)
        self.assertEqual(("REJECTED", "NOT_ARMED"), (event.state, event.reason))
        event = self.relay.arm(10_000_000_000)
        self.assertEqual("ARMED", event.state)
        self.assertEqual(0, self.relay.forwarded_count)
        self.assertEqual(0, self.relay.ignored_count)

    def test_prearm_measurement_is_rejected_after_arm(self):
        self.relay.arm(10_000_000_100)
        event = self.relay.offer_pose(self.key, "odom", "pose", 10_000_000_200)
        self.assertEqual(("REJECTED", "PRE_ARM_MEASUREMENT"),
                         (event.state, event.reason))

    def test_out_of_order_exact_pair_forwards_once_and_preserves_payload(self):
        self.relay.arm(9_000_000_000)
        waiting = self.relay.offer_status(
            parse_bridge_publication(self.status()), 10_000_000_200)
        self.assertEqual("WAITING_FOR_PAIR", waiting.state)
        forwarded = self.relay.offer_pose(
            self.key, "odom", {"pose": "opaque"}, 10_000_000_250)
        self.assertEqual("FORWARDED", forwarded.state)
        self.assertEqual(self.key, forwarded.key)
        self.assertEqual({"pose": "opaque"}, forwarded.payload)
        self.assertEqual(1, self.relay.forwarded_count)

    def test_mismatched_source_key_does_not_pair_and_expires(self):
        self.relay.arm(9_000_000_000)
        other = measurement_key(10, 101, 8)
        self.relay.offer_status(parse_bridge_publication(self.status()), 10_000_000_200)
        waiting = self.relay.offer_pose(other, "odom", "other", 10_000_000_250)
        self.assertEqual("WAITING_FOR_PAIR", waiting.state)
        expired = self.relay.expire(10_300_000_300)
        self.assertEqual(2, len(expired))
        self.assertTrue(all(event.reason == "UNPAIRED_TIMEOUT" for event in expired))

    def test_wrong_bridge_state_calibration_or_frames_fail_closed(self):
        cases = (
            ({"state": "REJECTED"}, "BRIDGE_NOT_PUBLISHED"),
            ({"reason": "STALE"}, "BRIDGE_NOT_VALID"),
            ({"calibration_id": "wrong"}, "CALIBRATION_MISMATCH"),
            ({"source_frame": "map"}, "SOURCE_FRAME_MISMATCH"),
            ({"target_frame": "map"}, "TARGET_FRAME_MISMATCH"),
        )
        for updates, reason in cases:
            with self.subTest(reason=reason), self.assertRaises(RelayRejected) as context:
                publication = parse_bridge_publication(self.status(**updates))
                self.relay.validate_publication(publication)
            self.assertEqual(reason, context.exception.reason)

    def test_nonpublication_audit_status_is_ignored_before_strict_parse(self):
        self.relay.arm(9_000_000_000)
        waiting = json.dumps({"state": "WAITING", "reason": "NO_POSE"})
        self.assertFalse(is_published_bridge_status(waiting))
        self.assertEqual("ARMED", self.relay.state)

        with self.assertRaises(RelayRejected) as context:
            is_published_bridge_status("not-json")
        self.assertEqual("INVALID_BRIDGE_STATUS", context.exception.reason)

        self.assertTrue(is_published_bridge_status(self.status()))

    def test_all_later_valid_pairs_are_duplicate_ignored_without_rearm(self):
        self.relay.arm(9_000_000_000)
        self.relay.offer_pose(self.key, "odom", "first", 10_000_000_200)
        first = self.relay.offer_status(
            parse_bridge_publication(self.status()), 10_000_000_250)
        self.assertEqual("FORWARDED", first.state)
        second_key = measurement_key(11, 100, 8)
        self.relay.offer_pose(second_key, "odom", "second", 11_000_000_200)
        duplicate = self.relay.offer_status(
            parse_bridge_publication(self.status(second_key)), 11_000_000_250)
        self.assertEqual(("DUPLICATE_IGNORED", "ONE_SHOT_COMPLETE"),
                         (duplicate.state, duplicate.reason))
        self.assertEqual(second_key, duplicate.key)
        self.assertEqual(1, self.relay.forwarded_count)
        self.assertEqual(1, self.relay.ignored_count)
        with self.assertRaisesRegex(RelayRejected, "already armed"):
            self.relay.arm(12_000_000_000)


if __name__ == "__main__":
    unittest.main()
