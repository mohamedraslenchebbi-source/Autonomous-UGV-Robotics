
import math
import unittest

from wheel_odometry import WheelOdometry


class TestWheelOdometry(unittest.TestCase):

    def test_straight_motion(self):
        odometry = WheelOdometry(0.1, 0.5)

        x, y, theta = odometry.update(5.0, 5.0, 1.0)

        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(theta, 0.0)

    def test_left_turn(self):
        odometry = WheelOdometry(0.1, 0.5)

        x, y, theta = odometry.update(3.0, 5.0, 1.0)

        self.assertGreater(theta, 0.0)
        self.assertGreater(y, 0.0)

    def test_rotation_in_place(self):
        odometry = WheelOdometry(0.1, 0.5)

        x, y, theta = odometry.update(-5.0, 5.0, 1.0)

        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(theta, 2.0)

    def test_no_movement(self):
        odometry = WheelOdometry(0.1, 0.5)

        x, y, theta = odometry.update(0.0, 0.0, 1.0)

        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(theta, 0.0)


if __name__ == "__main__":
    unittest.main()

