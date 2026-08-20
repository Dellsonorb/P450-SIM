#!/usr/bin/env python3

import pathlib
import unittest

from aerial_ground_bridge.ground_overlay import (
    load_overlay_config,
    verify_ground_repository,
)


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
GROUND = pathlib.Path("/home/lu/navCarProject_ws/bunker_aubo_ws")
EXPECTED_COMMIT = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
EXPECTED_PACKAGES = {
    "aubo_description",
    "bunker_description",
    "dh_ag95_description",
    "roboticsgroup_gazebo_plugins",
    "bunker_aubo_description",
    "bunker_aubo_gazebo",
    "bunker_aubo_moveit_config",
    "brick_rgbd_perception",
    "brick_visual_pick",
    "brick_pick_demo",
}


class Step3AOverlayTest(unittest.TestCase):
    def test_manipulation_overlay_is_exact_and_excludes_navigation(self):
        config = load_overlay_config(
            PACKAGE / "config" / "ground_manipulation_overlay.yaml")
        self.assertEqual(EXPECTED_COMMIT, config.expected_commit)
        self.assertEqual(EXPECTED_PACKAGES,
                         {item.name for item in config.packages})
        self.assertFalse(any(item.name in {
            "bunker_navigation",
            "ground_pick_orchestrator",
            "brick_initial_discovery",
        } for item in config.packages))

    def test_authoritative_ground_matches_exact_commit_and_is_clean(self):
        config = load_overlay_config(
            PACKAGE / "config" / "ground_manipulation_overlay.yaml")
        provenance = verify_ground_repository(GROUND, config)
        self.assertTrue(provenance.clean)
        self.assertEqual(EXPECTED_COMMIT, provenance.commit)
        self.assertEqual(64, len(provenance.source_sha256))


if __name__ == "__main__":
    unittest.main()
