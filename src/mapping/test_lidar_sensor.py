
import unittest
import numpy as np

from lidar_sensor import LidarSensor


class TestLidarSensor(unittest.TestCase):

    def setUp(self):
        self.world = np.zeros((20, 20), dtype=int)

        # Add an obstacle
        self.world[10, 12] = 1

        self.lidar = LidarSensor(
            max_range=8.0,
            num_rays=360,
            resolution=0.5
        )

    def test_scan_returns_360_rays(self):
        angles, ranges = self.lidar.scan(
            self.world, 5.0, 5.0
        )

        self.assertEqual(len(angles), 360)
        self.assertEqual(len(ranges), 360)

    def test_detects_obstacle(self):
        angles, ranges = self.lidar.scan(
            self.world, 5.0, 5.0
        )

        self.assertTrue(np.any(ranges < 8.0))

    def test_ranges_are_positive(self):
        _, ranges = self.lidar.scan(
            self.world, 5.0, 5.0
        )

        self.assertTrue(np.all(ranges >= 0))

    def test_ranges_do_not_exceed_maximum(self):
        _, ranges = self.lidar.scan(
            self.world, 5.0, 5.0
        )

        self.assertTrue(np.all(ranges <= 8.0))


if __name__ == "__main__":
    unittest.main()
