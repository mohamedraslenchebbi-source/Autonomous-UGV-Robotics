
import matplotlib.pyplot as plt

from occupancy_grid import OccupancyGrid


# Create occupancy grid
grid_map = OccupancyGrid(
    width=30,
    height=30,
    resolution=0.5
)

# Simulate explored free areas
for x in range(5, 25):
    for y in range(5, 25):
        grid_map.set_cell(x, y, OccupancyGrid.FREE)

# Simulate obstacles
obstacles = [
    (10, 10),
    (11, 10),
    (12, 10),
    (15, 15),
    (15, 16),
    (15, 17),
    (20, 20),
    (21, 20),
    (22, 20)
]

for x, y in obstacles:
    grid_map.set_cell(
        x, y, OccupancyGrid.OCCUPIED
    )

# Get map
occupancy_grid = grid_map.get_map()

# Visualization
plt.figure(figsize=(9, 8))

plt.imshow(
    occupancy_grid,
    cmap="gray_r",
    origin="lower",
    vmin=-1,
    vmax=1
)

plt.colorbar(
    ticks=[-1, 0, 1],
    label="Occupancy State"
)

plt.xticks(range(0, 30, 2))
plt.yticks(range(0, 30, 2))

plt.xlabel("X Position (Grid Cells)")
plt.ylabel("Y Position (Grid Cells)")
plt.title("UGV - Occupancy Grid Mapping")

plt.grid(alpha=0.2)
plt.tight_layout()

plt.savefig(
    "results/occupancy_grid_mapping.png",
    dpi=300
)

plt.show()

print("Occupancy Grid Mapping simulation completed.")
print(f"Map dimensions: {grid_map.width} x {grid_map.height}")
print(f"Resolution: {grid_map.resolution} m/cell")
print(f"Number of obstacles: {len(obstacles)}")
