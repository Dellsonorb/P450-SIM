#!/usr/bin/env python3

import pathlib
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class Step2MonitorContractTest(unittest.TestCase):
    def test_monitor_records_every_required_runtime_source(self):
        source = (PACKAGE / "scripts" / "m2_step2_smoke_monitor.py").read_text()
        for token in (
            "/uav1/camera/color/image_raw",
            "/uav1/camera/depth/image_raw",
            "/m1_aerial_brick_pose/brick_pose",
            "/m1_aerial_brick_pose/quality_status",
            "/ground_pick/known_brick_pose",
            "/ground_pick/aerial_bridge/status",
            "/ground_pick/aerial_bridge/calibration_status",
            "/m2/one_shot_relay/status",
            "/bunker/approach_pose",
            "/bunker/approach_status",
            "/cmd_vel",
            "/odom",
            "/gazebo/get_model_state",
            "lookup_transform",
            "measurement_stamp",
            "relay_armed_at_ns",
            "relay_forwarded_status",
            "relay_event_counts",
            "validate_provenance",
            "DUPLICATE_IGNORED",
            "ARRIVED",
            "forbidden_nodes",
        ):
            self.assertIn(token, source)

    def test_monitor_is_installed_but_not_part_of_nonacceptance_shared_launch(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        shared = (PACKAGE / "launch" / "m2_step2_shared_world.launch").read_text()
        self.assertIn("scripts/m2_step2_smoke_monitor.py", cmake)
        self.assertNotIn("m2_step2_smoke_monitor.py", shared)

    def test_bounded_runner_and_manifest_writer_are_installed(self):
        cmake = (PACKAGE / "CMakeLists.txt").read_text()
        runner = (PACKAGE / "scripts" / "run_m2_step2_smoke.bash").read_text()
        launch = (PACKAGE / "launch" / "m2_step2_smoke.launch").read_text()
        for script in ("run_m2_step2_smoke.bash", "write_m2_step2_manifest.py"):
            self.assertIn("scripts/" + script, cmake)
        for token in (
                "status --porcelain", "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
                "prepare_ground_noetic_overlay.py", "provenance_file",
                "PIPESTATUS[0]", "result.json", "runtime.log"):
            self.assertIn(token, runner)
        self.assertIn("provenance_file", launch)


if __name__ == "__main__":
    unittest.main()
