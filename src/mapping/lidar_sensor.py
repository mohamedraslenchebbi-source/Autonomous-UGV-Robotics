
import numpy as np


class LidarSensor:

    def __init__(self, max_range=8.0, num_rays=360, resolution=0.5):
        self.max_range = max_range
        self.num_rays = num_rays
        self.resolution = resolution

    def scan(self, world_map, robot_x, robot_y, robot_theta=0.0):

        angles = np.linspace(
            0,
            2 * np.pi,
            self.num_rays,
            endpoint=False
        ) + robot_theta

        ranges = []

        step = self.resolution / 4

        for angle in angles:

            distance = 0.0

            while distance < self.max_range:

                x = robot_x + distance * np.cos(angle)
                y = robot_y + distance * np.sin(angle)

                grid_x = int(x / self.resolution)
                grid_y = int(y / self.resolution)

                # Check map boundaries
                if (
                    grid_y < 0
                    or grid_y >= world_map.shape[0]
                    or grid_x < 0
                    or grid_x >= world_map.shape[1]
                ):
                    distance = self.max_range
                    break

                # Stop when an obstacle is detected
                if world_map[grid_y, grid_x] == 1:
                    break

                distance += step

            ranges.append(min(distance, self.max_range))

        return angles, np.array(ranges)
