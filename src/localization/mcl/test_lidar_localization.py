import unittest
import numpy as np

from lidar_localization import LidarLocalization


class TestLidarLocalization(unittest.TestCase):

    def setUp(self):
        self.world_map = np.zeros((20, 20), dtype=int)
        self.world_map[10, 12] = 1

        self.lidar = LidarLocalization(
            occupancy_map=self.world_map,
            resolution=1.0,
            max_range=8.0,
            num_rays=36
        )

    def test_scan_has_correct_number_of_rays(self):
        ranges = self.lidar.predict_scan((5, 10, 0))
        self.assertEqual(len(ranges), 36)

    def test_ranges_are_positive(self):
        ranges = self.lidar.predict_scan((5, 10, 0))
        self.assertTrue(np.all(ranges > 0))

    def test_ranges_do_not_exceed_maximum(self):
        ranges = self.lidar.predict_scan((5, 10, 0))
        self.assertTrue(np.all(ranges <= 8.0))

    def test_detects_obstacle(self):
        ranges = self.lidar.predict_scan((5, 10, 0))
        self.assertLess(ranges[0], 8.0)

    def test_returns_numpy_array(self):
        ranges = self.lidar.predict_scan((5, 10, 0))
        self.assertIsInstance(ranges, np.ndarray)


if __name__ == "__main__":
    unittest.main()