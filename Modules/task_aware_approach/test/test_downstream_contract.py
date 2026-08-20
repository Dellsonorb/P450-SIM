#!/usr/bin/env python3
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


MODULES = Path(__file__).resolve().parents[2]
PACKAGE = Path(__file__).resolve().parents[1]
FROZEN = MODULES / "aerial_ground_bridge" / "launch" / "frozen_ground_complete_noetic.launch"
SHARED = MODULES / "ground_aerial_benchmark" / "launch" / "shared_ground_downstream.launch"
M4 = PACKAGE / "launch" / "m4_ground_downstream.launch"


def _root(path):
    return ET.parse(str(path)).getroot()


class DownstreamAdapterContractTest(unittest.TestCase):
    def test_pose_only_overlay_switch_defaults_true_and_guards_exactly_one_node(self):
        self.assertTrue(FROZEN.is_file())
        root = _root(FROZEN)
        args = {item.attrib["name"]: item.attrib.get("default")
                for item in root.findall("arg")}
        self.assertEqual("true", args.get("start_pose_only_approach"))
        nodes = [node for node in root.findall("node")
                 if node.attrib.get("name") == "approach_pose_generator"]
        self.assertEqual(1, len(nodes))
        self.assertEqual(
            "$(arg start_pose_only_approach)", nodes[0].attrib.get("if"))

    def test_existing_shared_downstream_propagates_default_without_selecting_m4(self):
        self.assertTrue(SHARED.is_file())
        root = _root(SHARED)
        args = {item.attrib["name"]: item.attrib.get("default")
                for item in root.findall("arg")}
        self.assertEqual("true", args.get("start_pose_only_approach"))
        includes = root.findall("include")
        frozen = next(item for item in includes
                      if "frozen_ground_complete_noetic.launch"
                      in item.attrib.get("file", ""))
        self.assertIn("$(eval find(", frozen.attrib["file"])
        forwarded = {arg.attrib["name"]: arg.attrib.get("value")
                     for arg in frozen.findall("arg")}
        self.assertEqual(
            "$(arg start_pose_only_approach)",
            forwarded.get("start_pose_only_approach"),
        )
        text = SHARED.read_text(encoding="utf-8")
        self.assertNotIn("task_aware_approach_node.py", text)

    def test_m4_launch_is_the_only_explicit_opt_in_and_reuses_frozen_chain(self):
        self.assertTrue(M4.is_file(), "missing M4 downstream launch")
        root = _root(M4)
        includes = root.findall("include")
        self.assertEqual(1, len(includes))
        self.assertIn("shared_ground_downstream.launch", includes[0].attrib["file"])
        self.assertIn("$(eval find(", includes[0].attrib["file"])
        forwarded = {arg.attrib["name"]: arg.attrib.get("value")
                     for arg in includes[0].findall("arg")}
        self.assertEqual("false", forwarded.get("start_pose_only_approach"))
        nodes = [node for node in root.findall("node")
                 if node.attrib.get("pkg") == "task_aware_approach"]
        self.assertEqual(2, len(nodes))
        self.assertEqual(
            {"task_aware_approach_node.py",
             "restamped_source_key_relay_node.py"},
            {node.attrib.get("type") for node in nodes},
        )
        text = M4.read_text(encoding="utf-8")
        self.assertIn("task_aware_approach.yaml", text)
        self.assertIn("/m4/keyed_approach_known_brick_pose", text)
        for forbidden in ("brick_pose_gate.py", "move_group", "arm_controller"):
            self.assertNotIn(forbidden, text)

    def test_no_existing_m2_or_m3_launch_disables_pose_only_default(self):
        offenders = []
        for path in (
                list((MODULES / "aerial_ground_bridge" / "launch").glob("*.launch"))
                + list((MODULES / "ground_aerial_benchmark" / "launch").glob("*.launch"))):
            if path in (FROZEN, SHARED):
                continue
            text = path.read_text(encoding="utf-8")
            if "start_pose_only_approach" in text:
                offenders.append(str(path))
        self.assertEqual([], offenders)

    def test_existing_m4_launch_does_not_opt_into_m5_mode(self):
        self.assertNotIn("m5_task_aware", M4.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
