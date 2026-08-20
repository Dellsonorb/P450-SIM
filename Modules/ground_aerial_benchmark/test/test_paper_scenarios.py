import collections
import pathlib
import sys
import unittest


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from ground_aerial_benchmark.paper_scenarios import (  # noqa: E402
    PaperScenarioError,
    canonical_paper_scenario_hash,
    load_paper_matrix,
    paper_strategy_trial_order,
)


class PaperScenarioTest(unittest.TestCase):
    def setUp(self):
        self.path = PACKAGE / "config" / "paper_benchmark_matrix.yaml"
        self.matrix = load_paper_matrix(str(self.path))

    def test_matrix_has_exact_four_six_four_four_condition_counts(self):
        counts = collections.Counter(
            item.condition for item in self.matrix.scenarios)
        self.assertEqual(
            {"O0T0": 4, "O1T0": 6, "O0T1": 4, "O1T1": 4},
            dict(counts),
        )
        self.assertEqual(18, self.matrix.expected_count)
        self.assertEqual(18, len(self.matrix.scenarios))
        self.assertEqual(18, len(set(
            item.scenario_id for item in self.matrix.scenarios)))

    def test_pair_order_is_ground_then_aerial_for_identical_geometry(self):
        order = paper_strategy_trial_order(self.matrix)
        self.assertEqual(36, len(order))
        for index, scenario in enumerate(self.matrix.scenarios):
            pair = order[index * 2:index * 2 + 2]
            self.assertEqual(
                [(scenario.scenario_id, "ground"),
                 (scenario.scenario_id, "aerial")],
                [(item.scenario_id, strategy) for item, strategy in pair],
            )
            self.assertEqual(
                canonical_paper_scenario_hash(pair[0][0]),
                canonical_paper_scenario_hash(pair[1][0]),
            )

    def test_obstacle_roles_match_independent_condition_axes(self):
        for scenario in self.matrix.scenarios:
            roles = collections.Counter(item.role for item in scenario.obstacles)
            expected_occlusion = scenario.condition.startswith("O1")
            expected_traversal = scenario.condition.endswith("T1")
            self.assertEqual(int(expected_occlusion), roles["occlusion"],
                             scenario.scenario_id)
            self.assertEqual(int(expected_traversal), roles["traversal"],
                             scenario.scenario_id)
            if scenario.condition == "O1T1":
                self.assertEqual(2, len(set(
                    item.model for item in scenario.obstacles)))

    def test_occlusion_axis_blocks_ground_proxy_but_not_p450_view(self):
        for scenario in self.matrix.scenarios:
            self.assertTrue(scenario.p450_visibility_clear(),
                            scenario.scenario_id)
            self.assertEqual(
                scenario.condition.startswith("O1"),
                scenario.ground_view_occluded(),
                scenario.scenario_id,
            )
            for obstacle in scenario._obstacles("occlusion"):
                self.assertGreaterEqual(
                    obstacle.size[1], 1.2,
                    "O1 screen must cover the full nine-view lateral sweep: "
                    + scenario.scenario_id,
                )

    def test_traversability_axis_has_declared_geometric_effect(self):
        for scenario in self.matrix.scenarios:
            self.assertTrue(scenario.initial_geometry_clear(),
                            scenario.scenario_id)
            for obstacle in scenario._obstacles("traversal"):
                self.assertGreaterEqual(
                    scenario.initial_planar_clearance(obstacle), 0.08,
                    scenario.scenario_id,
                )
            if scenario.condition.endswith("T0"):
                self.assertTrue(scenario.has_clear_frozen_route(),
                                scenario.scenario_id)
            else:
                self.assertTrue(scenario.nominal_route_restricted(),
                                scenario.scenario_id)
                obstacle = scenario._obstacles("traversal")[0]
                self.assertGreaterEqual(
                    max(obstacle.size[:2]), 2.5,
                    "T1 must contain a material corridor barrier: " +
                    scenario.scenario_id,
                )

    def test_invalid_condition_count_is_rejected(self):
        document = self.matrix.as_document()
        document["expected_count"] = 17
        with self.assertRaisesRegex(PaperScenarioError, "exactly 18"):
            load_paper_matrix(document)


if __name__ == "__main__":
    unittest.main()
