import unittest

import numpy as np

from brick_initial_discovery.image_gate import (geometry_is_acceptable,
                                                 mask_touches_border)


class ImageGateTest(unittest.TestCase):
    def test_detects_any_component_in_configured_border_band(self):
        mask = np.zeros((8, 10), dtype=np.uint8)
        mask[3:6, 4:7] = 255
        self.assertFalse(mask_touches_border(mask, 1))
        mask[2:4, 0:2] = 255
        self.assertTrue(mask_touches_border(mask, 1))
        self.assertTrue(mask_touches_border(mask, 2))

    def test_rejects_invalid_shape_or_margin(self):
        with self.assertRaises(ValueError):
            mask_touches_border(np.zeros((3, 3, 1)), 1)
        with self.assertRaises(ValueError):
            mask_touches_border(np.zeros((3, 3)), 0)

    def test_border_requires_nearly_complete_known_box_dimensions(self):
        self.assertTrue(geometry_is_acceptable(False, 0.5, 0.5, 0.92))
        self.assertTrue(geometry_is_acceptable(True, 0.99, 0.96, 0.92))
        self.assertFalse(geometry_is_acceptable(True, 0.90, 1.00, 0.92))


if __name__ == '__main__':
    unittest.main()
