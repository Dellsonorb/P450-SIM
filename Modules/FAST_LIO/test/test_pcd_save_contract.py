#!/usr/bin/env python3

import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


class FastLioPcdSaveContractTest(unittest.TestCase):
    def test_mapping_exposes_exception_safe_trigger_service(self):
        source = (PACKAGE_ROOT / "src/laserMapping.cpp").read_text()
        self.assertIn("#include <std_srvs/Trigger.h>", source)
        self.assertIn("pcd_save_path", source)
        self.assertIn("save_pcd", source)
        self.assertIn("std_srvs::Trigger::Request", source)
        self.assertIn("std_srvs::Trigger::Response", source)
        self.assertIn("create_directories", source)
        self.assertIn("writeBinary", source)
        self.assertIn("catch (const", source)

    def test_launch_exposes_accumulation_and_destination(self):
        root = ET.parse(PACKAGE_ROOT / "launch/mapping_mid360_gazebo.launch").getroot()
        args = {node.attrib["name"]: node.attrib.get("default") for node in root.findall("arg")}
        self.assertEqual("false", args["pcd_save_en"])
        self.assertIn("fast_lio_map.pcd", args["pcd_save_path"])
        params = {node.attrib["name"]: node.attrib.get("value") for node in root.findall("param")}
        self.assertEqual("$(arg pcd_save_en)", params["pcd_save/pcd_save_en"])
        self.assertEqual("$(arg pcd_save_path)", params["pcd_save_path"])

    def test_catkin_and_manifest_depend_on_std_srvs(self):
        self.assertIn("std_srvs", (PACKAGE_ROOT / "CMakeLists.txt").read_text())
        self.assertIn("std_srvs", (PACKAGE_ROOT / "package.xml").read_text())


if __name__ == "__main__":
    unittest.main()
