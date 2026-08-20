#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class SmokeContractTest(unittest.TestCase):
    def test_runtime_probe_covers_exact_four_cases(self):
        source = (PACKAGE / "scripts" / "m2_smoke_probe.py").read_text()
        for token in (
            '"valid"',
            '"stale"',
            '"invalid"',
            '"tf_missing"',
            '"PUBLISHED"',
            '"STALE"',
            '"INVALID_QUATERNION"',
            '"TF_MISSING"',
            "expected_position",
            "header.stamp",
            "header.seq",
            "frame_id",
        ):
            self.assertIn(token, source)

    def test_runtime_launch_uses_nonidentity_calibration_and_missing_tf_node(self):
        launch = (PACKAGE / "test" / "m2_bridge_smoke.test").read_text()
        self.assertIn("smoke_non_identity_world_map_odom.yaml", launch)
        self.assertIn("m2_non_identity_smoke_2026-08-16", launch)
        self.assertIn("world_missing", launch)
        self.assertIn("odom_missing", launch)
        self.assertIn("m2_smoke_probe.py", launch)


if __name__ == "__main__":
    unittest.main()
