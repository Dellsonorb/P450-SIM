#!/usr/bin/env python3
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


class PackageContractTest(unittest.TestCase):
    def test_catkin_package_declares_and_installs_direct_runtime_contract(self):
        package_xml = PACKAGE_ROOT / "package.xml"
        cmake = PACKAGE_ROOT / "CMakeLists.txt"
        setup = PACKAGE_ROOT / "setup.py"
        for path in (package_xml, cmake, setup):
            self.assertTrue(path.is_file(), "missing {}".format(path))

        root = ET.parse(str(package_xml)).getroot()
        dependencies = {
            item.text.strip()
            for tag in ("depend", "exec_depend", "build_depend")
            for item in root.findall(tag)
            if item.text
        }
        required = {
            "actionlib", "actionlib_msgs", "bunker_navigation",
            "geometry_msgs", "move_base_msgs", "nav_msgs", "rospy",
            "std_msgs", "tf", "visualization_msgs",
        }
        self.assertEqual(set(), required - dependencies)

        cmake_text = cmake.read_text(encoding="utf-8")
        self.assertIn("catkin_python_setup()", cmake_text)
        self.assertIn("scripts/task_aware_approach_node.py", cmake_text)
        self.assertIn("install(DIRECTORY config docs launch", cmake_text)
        self.assertIn("catkin_add_nosetests(test)", cmake_text)

        setup_text = setup.read_text(encoding="utf-8")
        self.assertIn('packages=["task_aware_approach"]', setup_text)


if __name__ == "__main__":
    unittest.main()
