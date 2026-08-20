import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "src"
sys.path.insert(0, str(SOURCE))

from ground_aerial_benchmark.scenarios import (  # noqa: E402
    ScenarioError,
    canonical_scenario_hash,
    load_benchmark_scenario,
    load_benchmark_matrix,
    strategy_trial_order,
)


class BenchmarkScenarioTest(unittest.TestCase):
    def test_loads_one_rendered_scenario_with_the_same_strict_schema(self):
        matrix = load_benchmark_matrix(
            str(PACKAGE / "config" / "benchmark_matrix.yaml"))
        scenario = load_benchmark_scenario(matrix.scenarios[0].as_document())
        self.assertEqual(matrix.scenarios[0], scenario)

    def setUp(self):
        self.path = PACKAGE / "config" / "benchmark_matrix.yaml"
        self.matrix = load_benchmark_matrix(str(self.path))

    def test_matrix_has_fifteen_unique_scenarios_and_five_per_tier(self):
        self.assertEqual(15, self.matrix.expected_count)
        self.assertEqual(15, len(self.matrix.scenarios))
        identifiers = [item.scenario_id for item in self.matrix.scenarios]
        self.assertEqual(15, len(set(identifiers)))
        counts = {
            tier: sum(item.difficulty == tier for item in self.matrix.scenarios)
            for tier in ("Easy", "Medium", "Hard")
        }
        self.assertEqual({"Easy": 5, "Medium": 5, "Hard": 5}, counts)

    def test_pair_order_is_ground_then_aerial_for_each_identical_scene(self):
        order = strategy_trial_order(self.matrix)
        self.assertEqual(30, len(order))
        for index, scenario in enumerate(self.matrix.scenarios):
            pair = order[index * 2:index * 2 + 2]
            self.assertEqual(
                [(scenario.scenario_id, "ground"),
                 (scenario.scenario_id, "aerial")],
                [(item.scenario_id, strategy) for item, strategy in pair],
            )
            self.assertEqual(
                canonical_scenario_hash(pair[0][0]),
                canonical_scenario_hash(pair[1][0]),
            )

    def test_easy_is_exposed_and_medium_hard_use_real_geometry(self):
        for scenario in self.matrix.scenarios:
            if scenario.difficulty == "Easy":
                self.assertIsNone(scenario.occluder)
            else:
                self.assertIsNotNone(scenario.occluder)
                self.assertTrue(all(value > 0.0
                                    for value in scenario.occluder.size))
                self.assertGreater(scenario.occluder.pose[2], 0.0)
                self.assertIn(scenario.occluder.model,
                              ("medium_occluder", "hard_occluder"))
                self.assertGreaterEqual(
                    scenario.occluder_brick_xy_clearance(), 0.239,
                    scenario.scenario_id)
                # The low-angle Ground search camera occupies the first
                # ~0.75 m in front of the parked BUNKER.  The wall's near
                # face must remain beyond that swept volume with clearance;
                # otherwise motion failure is misclassified as occlusion.
                self.assertGreaterEqual(
                    (scenario.occluder.pose[0] -
                     scenario.occluder.size[0] * 0.5 -
                     scenario.bunker_pose[0]),
                    0.98, scenario.scenario_id)
                # Keep the real wall between the parked Ground camera and
                # brick, with enough footprint overlap to force a different
                # post-navigation grasp side.
                forward_gap = (scenario.brick_pose[0] -
                               scenario.occluder.pose[0])
                self.assertGreaterEqual(forward_gap, 0.25,
                                        scenario.scenario_id)
                self.assertLessEqual(forward_gap, 0.40,
                                     scenario.scenario_id)

    def test_p450_view_ray_is_not_intersected_by_ground_occluder(self):
        for scenario in self.matrix.scenarios:
            self.assertTrue(scenario.p450_visibility_clear(),
                            scenario.scenario_id)
            brick_error, bunker_error = scenario.p450_camera_heading_errors()
            self.assertLessEqual(brick_error, 0.30, scenario.scenario_id)
            self.assertGreaterEqual(bunker_error, 0.75, scenario.scenario_id)

    def test_initial_models_and_nominal_approach_have_no_intersections(self):
        for scenario in self.matrix.scenarios:
            self.assertTrue(scenario.initial_geometry_clear(),
                            scenario.scenario_id)
            self.assertTrue(scenario.has_nominal_safe_approach(),
                            scenario.scenario_id)

    def test_occlusion_scenes_force_a_clear_post_navigation_grasp_side(self):
        for scenario in self.matrix.scenarios:
            if scenario.occluder is None:
                continue
            # A real wall that remains on the direct arm-to-brick segment can
            # push the controlled AUBO away from its target.  The benchmark
            # must instead make the direct footprint unavailable and retain
            # at least one frozen, bearing-supported candidate whose BUNKER
            # footprint and complete planar grasp corridor are both clear.
            self.assertTrue(scenario.direct_approach_is_blocked(),
                            scenario.scenario_id)
            self.assertTrue(scenario.has_clear_supported_grasp_approach(),
                            scenario.scenario_id)

    def test_real_occluders_intersect_the_frozen_navigation_laser_plane(self):
        # Mobile spawn z=0.36 m plus the unchanged laser joint z=0.25 m.
        laser_world_z = 0.61
        for scenario in self.matrix.scenarios:
            if scenario.occluder is None:
                continue
            bottom = (scenario.occluder.pose[2] -
                      scenario.occluder.size[2] * 0.5)
            top = (scenario.occluder.pose[2] +
                   scenario.occluder.size[2] * 0.5)
            self.assertLessEqual(bottom, laser_world_z,
                                 scenario.scenario_id)
            self.assertGreaterEqual(top, laser_world_z,
                                    scenario.scenario_id)

    def test_invalid_expected_count_is_rejected(self):
        document = self.matrix.as_document()
        document["expected_count"] = 14
        with self.assertRaisesRegex(ScenarioError, "exactly 15"):
            load_benchmark_matrix(document)


if __name__ == "__main__":
    unittest.main()
