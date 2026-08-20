#!/usr/bin/env python3
import unittest

from task_aware_approach.approach_status_barrier import ApproachStatusBarrier


def status(state, seq=7, secs=12, nsecs=34):
    return {
        "state": state,
        "source_seq": seq,
        "measurement_stamp_secs": secs,
        "measurement_stamp_nsecs": nsecs,
    }


class ApproachStatusBarrierTest(unittest.TestCase):
    def setUp(self):
        self.barrier = ApproachStatusBarrier()

    def test_forwards_navigation_but_holds_arrived_until_exact_quiescence_key(self):
        self.assertEqual([status("NAVIGATING")],
                         self.barrier.offer(status("NAVIGATING")))
        self.assertEqual([], self.barrier.offer(status("ARRIVED")))
        self.assertEqual([], self.barrier.release(status("QUIESCED", seq=8)))
        self.assertEqual([status("ARRIVED")],
                         self.barrier.release(status("QUIESCED")))

    def test_rejection_is_forwarded_without_waiting(self):
        rejected = status("REJECTED")
        self.assertEqual([rejected], self.barrier.offer(rejected))

    def test_duplicate_arrived_and_release_do_not_republish(self):
        arrived = status("ARRIVED")
        self.assertEqual([], self.barrier.offer(arrived))
        self.assertEqual([], self.barrier.offer(arrived))
        self.assertEqual([arrived], self.barrier.release(status("QUIESCED")))
        self.assertEqual([], self.barrier.release(status("QUIESCED")))

    def test_malformed_or_conflicting_terminal_input_fails_closed(self):
        with self.assertRaises(ValueError):
            self.barrier.offer({"state": "ARRIVED"})
        self.barrier.offer(status("ARRIVED"))
        with self.assertRaises(ValueError):
            self.barrier.offer(status("ARRIVED", seq=8))


if __name__ == "__main__":
    unittest.main()
