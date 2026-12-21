import math
import unittest

from navsense_fusion.wheel_math import integrate_wheel_delta


class WheelMathTests(unittest.TestCase):
    def test_equal_wheel_travel_moves_forward_without_turning(self):
        x, y, yaw, vx, wz = integrate_wheel_delta(
            0.0, 0.0, 0.0, 10, 10, 1.0, 0.01, 0.2
        )
        self.assertAlmostEqual(x, 0.1)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(yaw, 0.0)
        self.assertAlmostEqual(vx, 0.1)
        self.assertAlmostEqual(wz, 0.0)

    def test_right_wheel_advancing_more_is_positive_left_yaw(self):
        _, _, yaw, _, wz = integrate_wheel_delta(
            0.0, 0.0, 0.0, 0, 10, 1.0, 0.01, 0.2
        )
        self.assertGreater(yaw, 0.0)
        self.assertGreater(wz, 0.0)

    def test_left_wheel_advancing_more_is_negative_right_yaw(self):
        _, _, yaw, _, wz = integrate_wheel_delta(
            0.0, 0.0, 0.0, 10, 0, 1.0, 0.01, 0.2
        )
        self.assertLess(yaw, 0.0)
        self.assertLess(wz, 0.0)

    def test_heading_wraps_to_minus_pi_pi(self):
        _, _, yaw, _, _ = integrate_wheel_delta(
            0.0, 0.0, math.pi - 0.01, 0, 10, 1.0, 0.01, 0.2
        )
        self.assertGreaterEqual(yaw, -math.pi)
        self.assertLessEqual(yaw, math.pi)

    def test_rejects_non_positive_time_interval(self):
        with self.assertRaises(ValueError):
            integrate_wheel_delta(0.0, 0.0, 0.0, 1, 1, 0.0, 0.01, 0.2)


if __name__ == "__main__":
    unittest.main()
