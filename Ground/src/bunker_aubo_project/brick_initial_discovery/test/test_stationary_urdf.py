from __future__ import division

import unittest
import xml.etree.ElementTree as ET

from brick_initial_discovery.stationary_urdf import normalize_ground_odom


class StationaryUrdfTest(unittest.TestCase):
    def test_odom_is_grounded_while_base_keeps_track_height(self):
        root = ET.fromstring(
            '<robot><joint name="world_to_odom"><origin xyz="0 0 0.36"/>'
            '</joint><joint name="odom_to_base"><origin xyz="0 0 0"/>'
            '</joint></robot>')

        normalize_ground_odom(root)

        joints = dict((joint.attrib['name'], joint)
                      for joint in root.findall('joint'))
        self.assertEqual('0 0 0',
                         joints['world_to_odom'].find('origin').attrib['xyz'])
        self.assertEqual('0 0 0.36',
                         joints['odom_to_base'].find('origin').attrib['xyz'])

    def test_missing_fixed_frame_contract_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_ground_odom(ET.fromstring('<robot/>'))


if __name__ == '__main__':
    unittest.main()
