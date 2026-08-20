#!/usr/bin/env python3
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class SensorQuiescerContractTest(unittest.TestCase):
    def test_plugin_deactivates_only_sensors_scoped_to_configured_p450(self):
        source = (ROOT / "src" / "m5_aerial_sensor_quiescer.cpp").read_text(
            encoding="utf-8")
        for token in (
            "WorldPlugin", "SensorManager::Instance()->GetSensors()",
            "ScopedName()", "modelName_", "SetActive(false)",
            "std_srvs::Trigger", "quiesce_aerial_sensors",
        ):
            self.assertIn(token, source)
        self.assertNotIn("delete_model", source)
        self.assertNotIn("bunker_aubo", source)

    def test_generated_world_loads_plugin_and_runner_builds_exact_source(self):
        renderer = (ROOT / "scripts" /
                    "render_m5_step2_trial_inputs.py").read_text(
                        encoding="utf-8")
        runner = (ROOT / "scripts" / "run_m5_step2_single.bash").read_text(
            encoding="utf-8")
        self.assertIn("libm5_aerial_sensor_quiescer.so", renderer)
        self.assertIn("m5_aerial_sensor_quiescer.cpp", runner)
        self.assertIn("GAZEBO_PLUGIN_PATH", runner)


if __name__ == "__main__":
    unittest.main()
