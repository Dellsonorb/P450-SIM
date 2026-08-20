#!/usr/bin/env python3
import unittest

from aerial_traversability.multiview import MultiViewEvidenceLifecycle


class MultiViewEvidenceLifecycleTest(unittest.TestCase):
    def test_disabled_mode_preserves_legacy_unconditional_cloud_acceptance(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=False)

        event = lifecycle.observe_state("MOVING:ignored")

        self.assertFalse(event.reset_required)
        self.assertEqual((True, "MULTIVIEW_DISABLED"), lifecycle.acceptance())
        lifecycle.record_accepted_frame()
        self.assertEqual({}, lifecycle.audit()["view_frame_counts"])

    def test_prefight_starts_one_generation_and_only_sampling_accepts(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=True)
        self.assertEqual((False, "MISSION_NOT_STARTED"), lifecycle.acceptance())

        event = lifecycle.observe_state("PREFLIGHT")

        self.assertTrue(event.reset_required)
        self.assertEqual("NEW_MISSION", event.reason)
        self.assertEqual(1, lifecycle.generation)
        self.assertEqual((False, "VIEW_NOT_SAMPLING"), lifecycle.acceptance())

        repeated = lifecycle.observe_state("PREFLIGHT")
        self.assertFalse(repeated.reset_required)
        self.assertEqual(1, lifecycle.generation)

        lifecycle.observe_state("SAMPLING:north_center")
        self.assertEqual(
            (True, "SAMPLING:north_center"), lifecycle.acceptance()
        )

    def test_records_only_accepted_sampling_frames_by_viewpoint(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=True)
        lifecycle.observe_state("PREFLIGHT")
        with self.assertRaises(RuntimeError):
            lifecycle.record_accepted_frame()

        lifecycle.observe_state("SAMPLING:north_center")
        lifecycle.record_accepted_frame()
        lifecycle.record_accepted_frame()
        lifecycle.observe_state("MOVING:north_west")
        self.assertEqual((False, "VIEW_NOT_SAMPLING"), lifecycle.acceptance())
        lifecycle.observe_state("SAMPLING:north_west")
        lifecycle.record_accepted_frame()

        audit = lifecycle.audit()
        self.assertEqual(
            {"north_center": 2, "north_west": 1},
            audit["view_frame_counts"],
        )
        self.assertEqual(
            ["north_center", "north_west"], audit["evidence_viewpoints"]
        )
        self.assertEqual("north_west", audit["active_viewpoint"])

    def test_evidence_started_latches_after_first_accepted_frame(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=True)
        lifecycle.observe_state("PREFLIGHT")
        lifecycle.observe_state("SAMPLING:north_center")
        self.assertFalse(lifecycle.evidence_started)

        lifecycle.record_accepted_frame()

        self.assertTrue(lifecycle.evidence_started)
        lifecycle.observe_state("MOVING:north_west")
        self.assertTrue(lifecycle.evidence_started)
        lifecycle.observe_state("PREFLIGHT")
        self.assertFalse(lifecycle.evidence_started)

    def test_new_mission_discards_all_previous_view_audit(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=True)
        lifecycle.observe_state("PREFLIGHT")
        lifecycle.observe_state("SAMPLING:north_center")
        lifecycle.record_accepted_frame()
        lifecycle.observe_state("MOVING:north_west")

        event = lifecycle.observe_state("PREFLIGHT")

        self.assertTrue(event.reset_required)
        self.assertEqual(2, lifecycle.generation)
        self.assertEqual([], lifecycle.audit()["evidence_viewpoints"])
        self.assertEqual({}, lifecycle.audit()["view_frame_counts"])

    def test_task_center_reset_clears_views_and_requires_new_sampling_event(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=True)
        lifecycle.observe_state("PREFLIGHT")
        lifecycle.observe_state("SAMPLING:north_center")
        lifecycle.record_accepted_frame()

        event = lifecycle.task_reset()

        self.assertTrue(event.reset_required)
        self.assertEqual("TASK_CENTER_RESET", event.reason)
        self.assertEqual(1, lifecycle.generation)
        self.assertEqual((False, "VIEW_NOT_SAMPLING"), lifecycle.acceptance())
        audit = lifecycle.audit()
        self.assertEqual(1, audit["task_reset_count"])
        self.assertEqual([], audit["evidence_viewpoints"])

    def test_empty_sampling_id_is_rejected(self):
        lifecycle = MultiViewEvidenceLifecycle(enabled=True)
        lifecycle.observe_state("PREFLIGHT")

        lifecycle.observe_state("SAMPLING:")

        self.assertEqual((False, "INVALID_VIEWPOINT_ID"), lifecycle.acceptance())


if __name__ == "__main__":
    unittest.main()
