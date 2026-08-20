import pathlib
import unittest
import xml.etree.ElementTree as ET


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


class SingleRunnerContractTest(unittest.TestCase):
    def test_runner_is_clean_bounded_and_cannot_reuse_a_result(self):
        text = (PACKAGE / "scripts" / "run_m3_single.bash").read_text()
        self.assertIn("status --porcelain=v1 --untracked-files=all", text)
        self.assertIn("72bea5be3a5d7944ee7413ca2bdcdab51baf6400", text)
        self.assertIn("test ! -e", text)
        self.assertIn("timeout --signal=INT --kill-after=20s", text)
        self.assertIn("write_m3_manifest.py", text)
        self.assertIn("render_m3_trial_inputs.py", text)
        self.assertNotIn("manual_brick_pose", text)

    def test_trial_launch_owns_exactly_one_gazebo_and_one_dynamic_brick(self):
        path = PACKAGE / "launch" / "m3_trial.launch"
        root = ET.parse(str(path)).getroot()
        text = path.read_text()
        self.assertEqual(1, text.count("empty_world.launch"))
        self.assertEqual(1, text.count("-model brick"))
        self.assertIn("m3_trial_orchestrator.py", text)
        spawn = next(node for node in root.findall("node")
                     if node.attrib.get("name") == "spawn_m3_brick")
        self.assertNotEqual("true", spawn.attrib.get("required"))
        self.assertNotIn("manual_brick_pose", text)
        self.assertNotIn("shared_ground_downstream.launch", text)
        self.assertNotIn("aerial_source.launch", text)

    def test_renderer_produces_one_canonical_scene_for_both_strategies(self):
        text = (PACKAGE / "scripts" /
                "render_m3_trial_inputs.py").read_text()
        self.assertIn("canonical_scenario_hash", text)
        self.assertIn("aerial-scenario.yaml", text)
        self.assertIn("viewpoint.yaml", text)
        self.assertIn("world.sdf", text)
        self.assertNotIn("expect_success", text)

    def test_matrix_runner_executes_all_pairs_once_without_retry_or_limit(self):
        text = (PACKAGE / "scripts" / "run_m3_matrix.py").read_text()
        self.assertIn("strategy_trial_order", text)
        self.assertIn("run_m3_single.bash", text)
        self.assertIn("summarize_benchmark", text)
        self.assertIn("build_matrix_manifest", text)
        self.assertNotIn("--limit", text)
        self.assertNotIn("retry", text.lower())
        self.assertNotIn("skip", text.lower())


if __name__ == "__main__":
    unittest.main()
