#!/usr/bin/env python3
import unittest

from system_baseline_freeze.pick_log_compat import normalize_pick_log_message


QUALIFIED = (
    "[VERIFY_GRASP] contact-qualified brick attachment; "
    "required_opening=0.055 maximum_opening=0.0952 preopened=1 "
    "gripper_q=0.287 left_contact=1 right_contact=1 "
    "brick_bracketed=1 opposed_normals=1 max_penetration=0.001"
)


class PickLogCompatibilityTest(unittest.TestCase):
    def test_normalizes_only_complete_physical_attachment_evidence(self):
        normalized, audit = normalize_pick_log_message(QUALIFIED)

        self.assertIn("[VERIFY_GRASP]", normalized)
        self.assertIn("attached", normalized)
        self.assertTrue(audit["normalized"])
        self.assertEqual("CONTACT_QUALIFIED_ATTACHMENT", audit["reason"])

    def test_missing_contact_or_geometry_proof_is_never_promoted(self):
        for token in (
                "preopened=1", "left_contact=1", "right_contact=1",
                "brick_bracketed=1", "opposed_normals=1"):
            original = QUALIFIED.replace(token, token.replace("=1", "=0"))
            normalized, audit = normalize_pick_log_message(original)
            self.assertEqual(original, normalized)
            self.assertFalse(audit["normalized"])

    def test_errors_and_unrelated_logs_pass_through(self):
        for original in (
                "[ERROR] " + QUALIFIED,
                "[VERIFY_GRASP] contact probe still running",
                "[PLAN_PREGRASP] points=5 duration=2.6"):
            normalized, audit = normalize_pick_log_message(original)
            self.assertEqual(original, normalized)
            self.assertFalse(audit["normalized"])

    def test_normalized_record_is_idempotent_and_cannot_loop(self):
        original = QUALIFIED + " attached=1"
        normalized, audit = normalize_pick_log_message(original)
        self.assertEqual(original, normalized)
        self.assertFalse(audit["normalized"])


if __name__ == "__main__":
    unittest.main()
