import numpy as np


class LidarLocalization:

    def __init__(self, occupancy_map, resolution=0.5,
                 max_range=8.0, num_rays=36):

        self.map = occupancy_map
        self.resolution = resolution
        self.max_range = max_range
        self.num_rays = num_rays

        self.angles = np.linspace(
            0,
            2 * np.pi,
            num_rays,
            endpoint=False
        )

    def predict_scan(self, pose):

        x, y, theta = pose
        expected_ranges = []

        step = self.resolution / 4

        for angle in self.angles:

            distance = 0.0
            ray_angle = theta + angle

            while distance < self.max_range:

                world_x = (
                    x + distance * np.cos(ray_angle)
                )

                world_y = (
                    y + distance * np.sin(ray_angle)
                )

                grid_x = int(world_x / self.resolution)
                grid_y = int(world_y / self.resolution)

                if (
                    grid_y < 0
                    or grid_y >= self.map.shape[0]
                    or grid_x < 0
                    or grid_x >= self.map.shape[1]
                ):
                    distance = self.max_range
                    break

                if self.map[grid_y, grid_x] == 1:
                    break

                distance += step

            expected_ranges.append(
                min(distance, self.max_range)
            )

        return np.array(expected_ranges)