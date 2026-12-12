
import numpy as np
import matplotlib.pyplot as plt

from occupancy_grid import OccupancyGrid
from lidar_sensor import LidarSensor


# 1. Create the simulated environment (ground truth)
resolution = 0.5

world_map = np.zeros((30, 30), dtype=int)

# Add obstacles
world_map[10, 10:16] = 1
world_map[15:21, 18] = 1
world_map[22, 5:12] = 1

# 2. Create the robot and LiDAR
robot_x = 7.0
robot_y = 7.0

lidar = LidarSensor(
    max_range=8.0,
    num_rays=360,
    resolution=resolution
)

# 3. Create an initially unknown occupancy grid
grid_map = OccupancyGrid(
    width=30,
    height=30,
    resolution=resolution
)

# 4. Perform a LiDAR scan
angles, ranges = lidar.scan(
    world_map,
    robot_x,
    robot_y
)

# 5. Integrate LiDAR measurements into the occupancy grid
for angle, distance in zip(angles, ranges):

    steps = int(distance / (resolution / 4))

    for step_index in range(steps + 1):

        current_distance = step_index * (resolution / 4)

        x = robot_x + current_distance * np.cos(angle)
        y = robot_y + current_distance * np.sin(angle)

        grid_x = int(x / resolution)
        grid_y = int(y / resolution)

        if not grid_map.is_valid(grid_x, grid_y):
            break

        # Mark the endpoint as occupied if an obstacle was detected
        if step_index == steps and distance < lidar.max_range:
            grid_map.set_cell(
                grid_x, grid_y, OccupancyGrid.OCCUPIED
            )
        else:
            grid_map.set_cell(
                grid_x, grid_y, OccupancyGrid.FREE
            )

# 6. Get the generated map
estimated_map = grid_map.get_map()

# 7. Visualize the results
fig, axes = plt.subplots(1, 2, figsize=(14, 6))

axes[0].imshow(
    world_map,
    cmap="gray_r",
    origin="lower",
    vmin=0,
    vmax=1
)

axes[0].scatter(
    robot_x / resolution,
    robot_y / resolution,
    color="red",
    marker="o",
    label="Robot"
)

axes[0].set_title("Simulated Environment")
axes[0].legend()

axes[1].imshow(
    estimated_map,
    cmap="gray_r",
    origin="lower",
    vmin=-1,
    vmax=1
)

axes[1].scatter(
    robot_x / resolution,
    robot_y / resolution,
    color="red",
    marker="o",
    label="Robot"
)

axes[1].set_title("LiDAR-Based Occupancy Grid")
axes[1].legend()

for ax in axes:
    ax.set_xlabel("X (Grid Cells)")
    ax.set_ylabel("Y (Grid Cells)")
    ax.grid(alpha=0.2)

plt.tight_layout()

plt.savefig(
    "results/lidar_occupancy_mapping.png",
    dpi=300
)

plt.show()

print("LiDAR mapping simulation completed.")
print(f"Number of LiDAR rays: {len(ranges)}")
print(f"Detected obstacle cells: {np.sum(estimated_map == OccupancyGrid.OCCUPIED)}")
print(f"Explored free cells: {np.sum(estimated_map == OccupancyGrid.FREE)}")
