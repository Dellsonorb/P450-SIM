#!/usr/bin/env python3
import unittest

from system_baseline_freeze.physics_compat import (
    PhysicsCompatibilityError,
    stabilize_noetic_ag95_world,
)


WORLD_4MS = b"""<?xml version='1.0'?>
<sdf version='1.6'><world name='probe'>
  <physics name='default_physics' default='1' type='ode'>
    <max_step_size>0.004</max_step_size>
    <real_time_factor>1.0</real_time_factor>
    <real_time_update_rate>250</real_time_update_rate>
    <ode><solver><type>quick</type><iters>50</iters><sor>1.3</sor></solver></ode>
  </physics>
</world></sdf>"""


class PhysicsCompatibilityTest(unittest.TestCase):
    def test_exact_4ms_world_is_converted_to_stable_1ms_without_other_changes(self):
        output, audit = stabilize_noetic_ag95_world(WORLD_4MS)
        text = output.decode("utf-8")
        self.assertIn("<max_step_size>0.001</max_step_size>", text)
        self.assertIn("<real_time_update_rate>1000</real_time_update_rate>", text)
        self.assertIn("<iters>50</iters>", text)
        self.assertIn("<sor>1.3</sor>", text)
        self.assertEqual(0.004, audit["source_max_step_size"])
        self.assertEqual(0.001, audit["effective_max_step_size"])
        self.assertEqual(250.0, audit["source_real_time_update_rate"])
        self.assertEqual(1000.0, audit["effective_real_time_update_rate"])
        self.assertEqual("AG95_NOETIC_GAZEBO11_STABILITY", audit["reason"])

    def test_unexpected_or_ambiguous_physics_fails_closed(self):
        for source in (
                WORLD_4MS.replace(b"0.004", b"0.002"),
                WORLD_4MS.replace(b"<physics", b"<physics/><physics", 1),
                b"<sdf version='1.6'><world name='probe'/></sdf>"):
            with self.assertRaises(PhysicsCompatibilityError):
                stabilize_noetic_ag95_world(source)

    def test_invalid_or_already_modified_rate_fails_closed(self):
        with self.assertRaises(PhysicsCompatibilityError):
            stabilize_noetic_ag95_world(
                WORLD_4MS.replace(b">250<", b">500<"))


if __name__ == "__main__":
    unittest.main()
