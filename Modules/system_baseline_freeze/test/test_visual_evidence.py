#!/usr/bin/env python3
import hashlib
import pathlib
import tempfile
import unittest

from system_baseline_freeze.visual_evidence import validate_visual_manifest


class VisualEvidenceTest(unittest.TestCase):
    def _fixture(self, proposal_count=3, accepted_count=1):
        directory = pathlib.Path(tempfile.mkdtemp(prefix="visual-evidence-test-"))
        files = {}
        for name in ("raw_rgb.png", "mask.png", "debug_rgb.png", "composite.png"):
            path = directory / name
            path.write_bytes(("evidence-" + name).encode())
            files[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        manifest = {
            "schema_version": 1,
            "entries": [{
                "viewpoint": "corridor_east",
                "measurement_stamp_ns": 123456789,
                "image_stamp_ns": 123456789,
                "source_seq": 7,
                "proposal_count": proposal_count,
                "accepted_candidate_count": accepted_count,
                "rejected_candidate_count": proposal_count - accepted_count,
                "selected_mask_pixels": 500,
                "robot_references": [
                    {
                        "frame": "aubo_i5_base_link",
                        "visible": False,
                        "selected_mask_pixels": None,
                    },
                    {
                        "frame": "forearm_link",
                        "visible": True,
                        "selected_mask_pixels": 0,
                    },
                ],
                "files": files,
            }],
        }
        return directory, manifest

    def test_exact_stamp_multi_proposal_evidence_passes(self):
        directory, manifest = self._fixture()
        checks = validate_visual_manifest(manifest, directory,
                                          require_distractor=True)
        self.assertTrue(all(checks.values()), checks)

    def test_visible_robot_excluded_from_mask_proves_same_image_separation(self):
        directory, manifest = self._fixture(proposal_count=1)
        checks = validate_visual_manifest(manifest, directory,
                                          require_distractor=True)
        self.assertTrue(checks["robot_structure_excluded"])
        self.assertTrue(checks["distractor_rejected"])

    def test_single_proposal_without_robot_projection_is_insufficient(self):
        directory, manifest = self._fixture(proposal_count=1)
        manifest["entries"][0]["robot_references"] = [{
            "frame": "aubo_i5_base_link",
            "visible": False,
            "selected_mask_pixels": None,
        }]
        checks = validate_visual_manifest(manifest, directory,
                                          require_distractor=True)
        self.assertFalse(checks["robot_structure_excluded"])
        self.assertFalse(checks["distractor_rejected"])

    def test_visible_robot_reference_selected_by_mask_fails_exclusion(self):
        directory, manifest = self._fixture(proposal_count=1)
        manifest["entries"][0]["robot_references"][1][
            "selected_mask_pixels"] = 4
        checks = validate_visual_manifest(manifest, directory,
                                          require_distractor=True)
        self.assertFalse(checks["robot_structure_excluded"])

    def test_stamp_or_hash_mismatch_fails_closed(self):
        directory, manifest = self._fixture()
        manifest["entries"][0]["image_stamp_ns"] += 1
        manifest["entries"][0]["files"]["mask.png"] = "0" * 64
        checks = validate_visual_manifest(manifest, directory,
                                          require_distractor=True)
        self.assertFalse(checks["exact_measurement_pair"])
        self.assertFalse(checks["artifact_hashes_valid"])


if __name__ == "__main__":
    unittest.main()
