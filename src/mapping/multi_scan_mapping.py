
import numpy as np
import matplotlib.pyplot as plt

from occupancy_grid import OccupancyGrid
from lidar_sensor import LidarSensor


class RobotTrajectory:

    def __init__(self, start_x, start_y):
        self.x = start_x
        self.y = start_y
        self.theta = 0.0

    def move(self, distance, rotation=0.0):
        self.theta += rotation

        self.x += distance * np.cos(self.theta)
        self.y += distance * np.sin(self.theta)

        return self.x, self.y, self.theta


def integrate_scan(grid_map, lidar, world_map, pose):

    robot_x, robot_y, robot_theta = pose

    angles, ranges = lidar.scan(
        world_map,
        robot_x,
        robot_y,
        robot_theta
    )

    step_size = grid_map.resolution / 4

    for angle, distance in zip(angles, ranges):

        steps = int(distance / step_size)

        for i in range(steps + 1):

            current_distance = i * step_size

            x = robot_x + current_distance * np.cos(angle)
            y = robot_y + current_distance * np.sin(angle)

            grid_x = int(x / grid_map.resolution)
            grid_y = int(y / grid_map.resolution)

            if not grid_map.is_valid(grid_x, grid_y):
                break

            if i == steps and distance < lidar.max_range:
                grid_map.set_cell(
                    grid_x, grid_y,
                    OccupancyGrid.OCCUPIED
                )
            else:
                grid_map.set_cell(
                    grid_x, grid_y,
                    OccupancyGrid.FREE
                )


if __name__ == "__main__":

    # 1. Create simulated environment
    resolution = 0.5

    world_map = np.zeros((30, 30), dtype=int)

    world_map[10, 10:16] = 1
    world_map[15:21, 18] = 1
    world_map[22, 5:12] = 1

    # 2. Initialize robot, LiDAR and occupancy grid
    robot = RobotTrajectory(7.0, 7.0)

    lidar = LidarSensor(
        max_range=8.0,
        num_rays=360,
        resolution=resolution
    )

    grid_map = OccupancyGrid(
        width=30,
        height=30,
        resolution=resolution
    )

    # 3. Perform multiple scans during movement
    trajectory = []

    for scan_number in range(10):

        pose = (robot.x, robot.y, robot.theta)
        trajectory.append((robot.x, robot.y))

        integrate_scan(
            grid_map,
            lidar,
            world_map,
            pose
        )

        robot.move(distance=0.5)

    # 4. Retrieve final map
    estimated_map = grid_map.get_map()

    # 5. Display results
    fig, axes = plt.subplots(1, 3, figsize=(17, 6))

    axes[0].imshow(
        world_map,
        cmap="gray_r",
        origin="lower",
        vmin=0,
        vmax=1
    )
    axes[0].set_title("Ground Truth")

    axes[1].imshow(
        world_map,
        cmap="gray_r",
        origin="lower",
        vmin=0,
        vmax=1
    )

    trajectory_array = np.array(trajectory)

    axes[1].plot(
        trajectory_array[:, 0] / resolution,
        trajectory_array[:, 1] / resolution,
        "r-o",
        markersize=4,
        label="Robot trajectory"
    )

    axes[1].set_title("Robot Trajectory")
    axes[1].legend()

    axes[2].imshow(
        estimated_map,
        cmap="gray_r",
        origin="lower",
        vmin=-1,
        vmax=1
    )
    axes[2].set_title("Multi-Scan Occupancy Grid")

    for ax in axes:
        ax.set_xlabel("X (Grid Cells)")
        ax.set_ylabel("Y (Grid Cells)")
        ax.grid(alpha=0.2)

    plt.tight_layout()

    plt.savefig(
        "results/multi_scan_mapping.png",
        dpi=300
    )

    plt.show()

    print("Multi-Scan Mapping completed.")
    print(f"Number of LiDAR scans: {len(trajectory)}")
    print(f"Total LiDAR rays: {len(trajectory) * lidar.num_rays}")
    print(
        f"Detected obstacle cells: "
        f"{np.sum(estimated_map == OccupancyGrid.OCCUPIED)}"
    )
    print(
        f"Explored free cells: "
        f"{np.sum(estimated_map == OccupancyGrid.FREE)}"
    )
