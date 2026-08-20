import pathlib
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "src"
sys.path.insert(0, str(SOURCE))

from ground_aerial_benchmark.paper_scenarios import load_paper_matrix  # noqa: E402


class PaperRunnerContractTest(unittest.TestCase):
    def test_renderer_builds_real_collision_and_visual_for_each_obstacle(self):
        matrix = load_paper_matrix(
            str(PACKAGE / "config" / "paper_benchmark_matrix.yaml"))
        scenario = next(item for item in matrix.scenarios
                        if item.condition == "O1T1")
        with tempfile.TemporaryDirectory() as directory:
            completed = subprocess.run(
                [sys.executable,
                 str(PACKAGE / "scripts" / "render_m3_trial_inputs.py"),
                 "--matrix", str(PACKAGE / "config" /
                                   "paper_benchmark_matrix.yaml"),
                 "--scenario-id", scenario.scenario_id,
                 "--output", directory],
                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                env={"PYTHONPATH": str(SOURCE)},
            )
            self.assertEqual(0, completed.returncode, completed.stderr)
            root = pathlib.Path(directory)
            world = ET.parse(str(root / "world.sdf"))
            models = {item.attrib["name"]: item
                      for item in world.findall("./world/model")}
            self.assertEqual(
                {item.model for item in scenario.obstacles
                 if item.role == "occlusion"}, set(models))
            traversal = ET.parse(str(root / "traversal-obstacle.sdf"))
            staged = {item.attrib["name"]: item
                      for item in traversal.findall("./model")}
            self.assertEqual(
                {item.model for item in scenario.obstacles
                 if item.role == "traversal"}, set(staged))
            for obstacle in scenario.obstacles:
                model = (models if obstacle.role == "occlusion"
                         else staged)[obstacle.model]
                self.assertEqual(1, len(model.findall("./link/collision")))
                self.assertEqual(1, len(model.findall("./link/visual")))

    def test_traversal_is_staged_after_coarse_measurement_for_both_strategies(self):
        source = (PACKAGE / "scripts" / "m3_trial_orchestrator.py").read_text()
        ground = source[source.index("    def _run_ground_source"):
                        source.index("    def _abort_and_land_p450")]
        aerial = source[source.index("    def _run_aerial_source"):
                        source.index("    def _run_downstream")]
        self.assertLess(ground.index("self.source_finished"),
                        ground.index("_spawn_traversal_obstacle"))
        self.assertLess(ground.index("_spawn_traversal_obstacle"),
                        ground.index("_publish_coarse_once"))
        self.assertLess(aerial.index("self.source_finished"),
                        aerial.index("_spawn_traversal_obstacle"))
        self.assertLess(aerial.index("_spawn_traversal_obstacle"),
                        aerial.index("_publish_coarse_once"))
        self.assertIn("_wait_traversal_costmap", ground)
        self.assertIn("_wait_traversal_costmap", aerial)

    def test_occlusion_geometry_is_removed_before_common_downstream_release(self):
        source = (PACKAGE / "scripts" / "m3_trial_orchestrator.py").read_text()
        ground = source[source.index("    def _run_ground_source"):
                        source.index("    def _abort_and_land_p450")]
        aerial = source[source.index("    def _run_aerial_source"):
                        source.index("    def _run_downstream")]
        for section in (ground, aerial):
            self.assertLess(section.index("self.source_finished"),
                            section.index("_remove_occlusion_obstacles"))
            self.assertLess(section.index("_remove_occlusion_obstacles"),
                            section.index("_publish_coarse_once"))
            self.assertIn("_wait_occlusion_costmap_clear", section)

    def test_runtime_adapter_keeps_pilot_and_accepts_paper_schema(self):
        from ground_aerial_benchmark.runtime_scenarios import (
            canonical_runtime_scenario_hash,
            load_runtime_matrix,
            load_runtime_scenario,
        )
        pilot = load_runtime_matrix(
            str(PACKAGE / "config" / "benchmark_matrix.yaml"))
        paper = load_runtime_matrix(
            str(PACKAGE / "config" / "paper_benchmark_matrix.yaml"))
        self.assertEqual(15, len(pilot.scenarios))
        self.assertEqual(18, len(paper.scenarios))
        selected = paper.scenarios[4]
        loaded = load_runtime_scenario(selected.as_document())
        self.assertEqual(selected, loaded)
        self.assertEqual("O1T0", loaded.difficulty)
        self.assertEqual(canonical_runtime_scenario_hash(selected),
                         canonical_runtime_scenario_hash(loaded))

    def test_single_runner_accepts_matrix_without_changing_pilot_default(self):
        text = (PACKAGE / "scripts" / "run_m3_single.bash").read_text()
        self.assertIn('--matrix) MATRIX="$2"; shift 2 ;;', text)
        self.assertIn('MATRIX="${PACKAGE_ROOT}/config/benchmark_matrix.yaml"',
                      text)
        self.assertIn('--matrix "${MATRIX}"', text)

    def test_orchestrator_uses_runtime_schema_dispatch(self):
        text = (PACKAGE / "scripts" / "m3_trial_orchestrator.py").read_text()
        self.assertIn("load_runtime_scenario", text)
        self.assertIn("canonical_runtime_scenario_hash", text)
        self.assertNotIn("load_benchmark_scenario", text)


if __name__ == "__main__":
    unittest.main()
