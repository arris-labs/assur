import sys
import unittest

from assur import coincident_point_translation


class PointCoincidenceTests(unittest.TestCase):
    def test_return_type_and_argument_order(self):
        translation = coincident_point_translation([5, 0, 2], [1, 3, 2])
        self.assertEqual(translation, (4.0, -3.0, 0.0))
        self.assertIsInstance(translation, tuple)
        self.assertTrue(all(isinstance(value, float) for value in translation))

    def test_rejects_nonfinite_coordinates(self):
        with self.assertRaisesRegex(ValueError, "point coordinates must be finite"):
            coincident_point_translation([0, 0, 0], [float("nan"), 0, 0])

    def test_rejects_overflow_from_finite_coordinates(self):
        limit = sys.float_info.max
        with self.assertRaisesRegex(ValueError, "required translation is out of range"):
            coincident_point_translation([limit, 0, 0], [-limit, 0, 0])
