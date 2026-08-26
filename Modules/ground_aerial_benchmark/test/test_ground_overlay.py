import pathlib
import os
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
sys.path.insert(0, str(REPO / "Modules" / "aerial_ground_bridge" / "src"))

from aerial_ground_bridge.ground_overlay import (  # noqa: E402
    load_overlay_config,
    verify_ground_repository,
)


class GroundBenchmarkOverlayTest(unittest.TestCase):
    def test_overlay_uses_exact_clean_ground_authority_and_minimal_packages(self):
        config = load_overlay_config(str(
            PACKAGE / "config" / "ground_benchmark_overlay.yaml"))
        self.assertEqual(
            "72bea5be3a5d7944ee7413ca2bdcdab51baf6400",
            config.expected_commit)
        self.assertEqual({
            "aubo_description", "bunker_description", "dh_ag95_description",
            "roboticsgroup_gazebo_plugins", "bunker_aubo_description",
            "bunker_aubo_gazebo", "bunker_aubo_moveit_config",
            "bunker_navigation", "brick_rgbd_perception",
            "brick_visual_pick", "brick_pick_demo",
            "brick_initial_discovery", "ground_pick_orchestrator",
        }, {item.name for item in config.packages})
        ground = pathlib.Path(os.environ.get(
            "P450_GROUND_AUTHORITY",
            str(REPO / ".external" / "ground-authority")))
        if not ground.is_dir():
            self.skipTest("set P450_GROUND_AUTHORITY for repository verification")
        config = config.__class__(str(ground.resolve()), config.expected_commit,
                                  config.packages)
        provenance = verify_ground_repository(ground, config)
        self.assertTrue(provenance.clean)
        self.assertEqual(config.expected_commit, provenance.commit)

    def test_noetic_search_adapter_reuses_frozen_normalizer(self):
        source = (PACKAGE / "scripts" /
                  "noetic_stationary_search_urdf.py").read_text()
        self.assertIn("decode_legacy_bytes_output", source)
        self.assertIn("normalize_ground_odom", source)
        self.assertIn("namespace_search_camera_plugins", source)
        self.assertIn("disable_controlled_subtree_gravity", source)
        self.assertNotIn("SetModelConfiguration", source)
        self.assertNotIn("set_model_state", source)


if __name__ == "__main__":
    unittest.main()
