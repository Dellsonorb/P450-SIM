#!/usr/bin/env python3
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parents[1]
M5_STEP1_PARENT = "dd73bc27"
M5_STEP1_EVIDENCE = "2f16773b"


class PackageContractTest(unittest.TestCase):
    def test_package_declares_standard_cloud_and_map_dependencies(self):
        package_xml = PACKAGE_ROOT / "package.xml"
        self.assertTrue(package_xml.is_file(), "missing package.xml")
        root = ET.parse(str(package_xml)).getroot()
        dependencies = {
            item.text.strip()
            for tag in ("depend", "exec_depend", "test_depend")
            for item in root.findall(tag)
            if item.text
        }
        required = {
            "brick_aerial_perception",
            "gazebo_msgs",
            "geometry_msgs",
            "nav_msgs",
            "prometheus_msgs",
            "roslaunch",
            "rospy",
            "sensor_msgs",
            "std_msgs",
            "std_srvs",
            "tf2_ros",
            "visualization_msgs",
            "rostest",
        }
        self.assertEqual(set(), required - dependencies)

    def test_python_package_and_install_contract_exist(self):
        cmake = PACKAGE_ROOT / "CMakeLists.txt"
        setup = PACKAGE_ROOT / "setup.py"
        init = PACKAGE_ROOT / "src" / "aerial_traversability" / "__init__.py"
        for path in (cmake, setup, init):
            self.assertTrue(path.is_file(), "missing {}".format(path))
        cmake_text = cmake.read_text(encoding="utf-8")
        self.assertIn("catkin_python_setup()", cmake_text)
        self.assertIn("catkin_add_nosetests(test)", cmake_text)
        self.assertIn("install(DIRECTORY config launch models rviz worlds", cmake_text)
        setup_text = setup.read_text(encoding="utf-8")
        self.assertIn('packages=["aerial_traversability"]', setup_text)

    def test_package_is_new_and_does_not_edit_frozen_modules(self):
        for commit in (M5_STEP1_PARENT, M5_STEP1_EVIDENCE):
            available = subprocess.run(
                ["git", "cat-file", "-e", commit + "^{commit}"],
                cwd=str(REPOSITORY_ROOT), check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL).returncode == 0
            if not available:
                self.skipTest(
                    "historical development commits are not in publication history")
        changed = subprocess.check_output(
            [
                "git",
                "diff",
                "--name-only",
                "{}..{}".format(M5_STEP1_PARENT, M5_STEP1_EVIDENCE),
            ],
            cwd=str(REPOSITORY_ROOT),
            text=True,
        ).splitlines()
        allowed = ("Modules/aerial_traversability/", "docs/superpowers/")
        self.assertTrue(
            all(path.startswith(allowed) for path in changed),
            "frozen path changed: {}".format(changed),
        )


if __name__ == "__main__":
    unittest.main()
