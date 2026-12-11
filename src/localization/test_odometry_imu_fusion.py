
import unittest

from odometry_imu_fusion import OdometryIMUFusion


class TestOdometryIMUFusion(unittest.TestCase):

    def test_straight_motion(self):
        fusion = OdometryIMUFusion(0.1, 0.5)

        x, y, theta = fusion.update(5.0, 5.0, 0.1)

        self.assertGreater(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(theta, 0.0, delta = 0.005)

    def test_orientation_changes_during_turn(self):
        fusion = OdometryIMUFusion(0.1, 0.5)

        x, y, theta = fusion.update(3.0, 5.0, 0.1)

        self.assertGreater(theta, 0.0)
        self.assertGreater(y, 0.0)

    def test_rotation_in_place(self):
        fusion = OdometryIMUFusion(0.1, 0.5)

        x, y, theta = fusion.update(-5.0, 5.0, 0.1)

        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertGreater(theta, 0.0)

    def test_initial_orientation(self):
        fusion = OdometryIMUFusion(0.1, 0.5)

        self.assertAlmostEqual(fusion.fused_orientation, 0.0)


if __name__ == "__main__":
    unittest.main()
