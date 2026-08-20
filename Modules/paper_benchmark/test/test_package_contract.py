#!/usr/bin/env python3
import os
import pathlib
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET


ROOT = pathlib.Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]


class PackageContractTest(unittest.TestCase):
    def test_catkin_metadata_and_direct_runtime_dependencies(self):
        cmake = (ROOT / "CMakeLists.txt").read_text()
        self.assertIn("catkin_python_setup()", cmake)
        self.assertIn("scripts/run_benchmark.py", cmake)
        package = ET.parse(ROOT / "package.xml").getroot()
        dependencies = {node.text for node in package.findall("exec_depend")}
        self.assertTrue({
            "python3-yaml", "roslaunch", "rosnode", "rosparam", "rostopic",
            "tf",
        }.issubset(dependencies))

    def test_cli_is_executable_and_readme_documents_both_grades(self):
        cli = ROOT / "scripts/run_benchmark.py"
        self.assertTrue(os.access(cli, os.X_OK))
        readme = (ROOT / "README.md").read_text()
        for token in ("--validate-only", "--mode development",
                      "--mode benchmark", "non-paper-grade",
                      "clear_nominal_side_up"):
            self.assertIn(token, readme)

    def test_validate_only_creates_no_trial_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            trial = pathlib.Path(directory) / "must-not-exist"
            environment = os.environ.copy()
            environment["PYTHONPATH"] = str(ROOT / "src")
            result = subprocess.run([
                str(ROOT / "scripts/run_benchmark.py"),
                "--scenario", str(ROOT / "config/demo_scenario.yaml"),
                "--baselines", str(ROOT / "config/baseline.yaml"),
                "--trial-dir", str(trial), "--mode", "benchmark",
                "--validate-only", "--repo-root", str(REPO),
            ], env=environment, stdout=subprocess.PIPE,
               stderr=subprocess.STDOUT, text=True, timeout=10.0, check=False)
            self.assertEqual(result.returncode, 0, result.stdout)
            self.assertIn('"valid": true', result.stdout)
            self.assertFalse(trial.exists())


if __name__ == "__main__":
    unittest.main()
