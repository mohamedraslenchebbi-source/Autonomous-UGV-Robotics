
import unittest
import numpy as np

from occupancy_grid import OccupancyGrid
from lidar_sensor import LidarSensor
from multi_scan_mapping import RobotTrajectory, integrate_scan


class TestMultiScanMapping(unittest.TestCase):

    def setUp(self):

        self.resolution = 0.5

        self.world_map = np.zeros((30, 30), dtype=int)
        self.world_map[10, 10:16] = 1

        self.grid_map = OccupancyGrid(
            width=30,
            height=30,
            resolution=self.resolution
        )

        self.lidar = LidarSensor(
            max_range=8.0,
            num_rays=360,
            resolution=self.resolution
        )

    def test_robot_moves_forward(self):

        robot = RobotTrajectory(7.0, 7.0)

        x, y, theta = robot.move(0.5)

        self.assertAlmostEqual(x, 7.5)
        self.assertAlmostEqual(y, 7.0)
        self.assertAlmostEqual(theta, 0.0)

    def test_scan_updates_occupancy_grid(self):

        integrate_scan(
            self.grid_map,
            self.lidar,
            self.world_map,
            (7.0, 7.0, 0.0)
        )

        estimated_map = self.grid_map.get_map()

        self.assertTrue(
            np.any(estimated_map == OccupancyGrid.FREE)
        )

        self.assertTrue(
            np.any(estimated_map == OccupancyGrid.OCCUPIED)
        )

    def test_multiple_scans_update_same_map(self):

        robot = RobotTrajectory(7.0, 7.0)

        for _ in range(3):

            integrate_scan(
                self.grid_map,
                self.lidar,
                self.world_map,
                (robot.x, robot.y, robot.theta)
            )

            robot.move(0.5)

        estimated_map = self.grid_map.get_map()

        self.assertGreater(
            np.sum(estimated_map != OccupancyGrid.UNKNOWN),
            0
        )


if __name__ == "__main__":
    unittest.main()
