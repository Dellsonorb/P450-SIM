#!/usr/bin/env python3

import copy
import pathlib
import tempfile
import unittest

import yaml

from aerial_ground_bridge.calibration import CalibrationError, load_calibration


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class CalibrationTest(unittest.TestCase):
    def valid_document(self):
        return {
            "calibration_id": "shared_gazebo_2026-08-16",
            "calibration_source": "gazebo_world_and_frozen_bunker_planar_plugin",
            "valid_for": "p450_ground_shared_gazebo_only",
            "transforms": [
                {
                    "parent": "world",
                    "child": "map",
                    "translation": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                },
                {
                    "parent": "map",
                    "child": "odom",
                    "translation": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                },
            ],
        }

    def load_document(self, document):
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as stream:
            yaml.safe_dump(document, stream)
            stream.flush()
            return load_calibration(stream.name)

    def test_loads_exact_audited_world_map_odom_chain(self):
        calibration = self.load_document(self.valid_document())
        self.assertEqual("shared_gazebo_2026-08-16", calibration.calibration_id)
        self.assertEqual(("world", "map"), (
            calibration.transforms[0].parent, calibration.transforms[0].child
        ))
        self.assertEqual(("map", "odom"), (
            calibration.transforms[1].parent, calibration.transforms[1].child
        ))

    def test_missing_or_empty_audit_metadata_is_rejected(self):
        for field in ("calibration_id", "calibration_source", "valid_for"):
            document = self.valid_document()
            document[field] = ""
            with self.subTest(field=field), self.assertRaises(CalibrationError):
                self.load_document(document)

    def test_wrong_chain_or_transform_count_is_rejected(self):
        document = self.valid_document()
        document["transforms"][0]["child"] = "odom"
        with self.assertRaises(CalibrationError):
            self.load_document(document)
        document = self.valid_document()
        document["transforms"] = document["transforms"][:1]
        with self.assertRaises(CalibrationError):
            self.load_document(document)

    def test_missing_extra_or_nonfinite_numeric_component_is_rejected(self):
        document = self.valid_document()
        del document["transforms"][0]["translation"]["z"]
        with self.assertRaises(CalibrationError):
            self.load_document(document)
        document = self.valid_document()
        document["transforms"][0]["translation"]["extra"] = 1.0
        with self.assertRaises(CalibrationError):
            self.load_document(document)
        document = self.valid_document()
        document["transforms"][0]["translation"]["x"] = float("nan")
        with self.assertRaises(CalibrationError):
            self.load_document(document)

    def test_invalid_or_nonplanar_rotation_is_rejected(self):
        document = self.valid_document()
        document["transforms"][0]["rotation"]["w"] = 0.0
        with self.assertRaises(CalibrationError):
            self.load_document(document)
        document = self.valid_document()
        document["transforms"][0]["rotation"] = {
            "x": 0.2, "y": 0.0, "z": 0.0, "w": 0.98,
        }
        with self.assertRaises(CalibrationError):
            self.load_document(document)

    def test_repository_calibrations_are_explicit_and_smoke_is_nonidentity(self):
        shared = load_calibration(str(
            PACKAGE / "config" / "shared_gazebo_world_map_odom.yaml"
        ))
        smoke = load_calibration(str(
            PACKAGE / "config" / "smoke_non_identity_world_map_odom.yaml"
        ))
        self.assertEqual("world", shared.transforms[0].parent)
        values = [value for transform in smoke.transforms
                  for value in transform.translation]
        self.assertTrue(any(abs(value) > 1e-9 for value in values))


if __name__ == "__main__":
    unittest.main()
