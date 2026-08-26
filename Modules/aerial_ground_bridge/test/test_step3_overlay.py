#!/usr/bin/env python3

import pathlib
import os
import unittest

from aerial_ground_bridge.ground_overlay import (
    load_overlay_config,
    verify_ground_repository,
)


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
GROUND = pathlib.Path(os.environ.get(
    "P450_GROUND_AUTHORITY", str(REPO / ".external" / "ground-authority")))
EXPECTED_COMMIT = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
EXPECTED_PACKAGES = {
    "aubo_description",
    "bunker_description",
    "dh_ag95_description",
    "roboticsgroup_gazebo_plugins",
    "bunker_aubo_description",
    "bunker_aubo_gazebo",
    "bunker_aubo_moveit_config",
    "bunker_navigation",
    "brick_rgbd_perception",
    "brick_visual_pick",
    "brick_pick_demo",
}


class Step3OverlayTest(unittest.TestCase):
    def config(self):
        return load_overlay_config(
            PACKAGE / "config" / "ground_complete_overlay.yaml")

    def test_complete_overlay_is_exact_union_of_verified_runtime_sets(self):
        config = self.config()
        navigation = load_overlay_config(
            PACKAGE / "config" / "ground_overlay.yaml")
        manipulation = load_overlay_config(
            PACKAGE / "config" / "ground_manipulation_overlay.yaml")
        names = {item.name for item in config.packages}
        self.assertEqual(EXPECTED_PACKAGES, names)
        self.assertEqual(
            names,
            {item.name for item in navigation.packages}
            | {item.name for item in manipulation.packages},
        )
        self.assertFalse(names & {
            "ground_pick_orchestrator",
            "brick_initial_discovery",
        })

    def test_complete_overlay_keeps_exact_clean_ground_authority(self):
        config = self.config()
        self.assertEqual(EXPECTED_COMMIT, config.expected_commit)
        if not GROUND.is_dir():
            self.skipTest("set P450_GROUND_AUTHORITY for repository verification")
        config = config.__class__(str(GROUND.resolve()), config.expected_commit,
                                  config.packages)
        provenance = verify_ground_repository(GROUND, config)
        self.assertEqual(EXPECTED_COMMIT, provenance.commit)
        self.assertTrue(provenance.clean)
        self.assertEqual(64, len(provenance.source_sha256))


if __name__ == "__main__":
    unittest.main()
