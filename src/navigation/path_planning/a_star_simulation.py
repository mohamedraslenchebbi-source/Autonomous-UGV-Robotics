
import os
import matplotlib.pyplot as plt
import numpy as np

from a_star import AStarPlanner


# Create a 20x20 grid
grid = np.zeros((20, 20), dtype=int)

# Add obstacles
grid[5:15, 8] = 1
grid[5, 8:15] = 1
grid[14, 8:15] = 1

# Define start and goal
start = (2, 2)
goal = (17, 17)

# Initialize A* planner
planner = AStarPlanner(grid.tolist())

# Calculate path
path = planner.plan(start, goal)

if path is None:
    print("No path found!")
else:
    print("Path found successfully!")
    print("Number of steps:", len(path))

    # Prepare visualization
    grid_visual = grid.copy()

    for row, col in path:
        grid_visual[row, col] = 2

    grid_visual[start] = 3
    grid_visual[goal] = 4

    plt.figure(figsize=(9, 8))
    plt.imshow(grid_visual, cmap="viridis", origin="upper")

    plt.scatter(
        start[1], start[0],
        color="blue", s=120, label="Start"
    )

    plt.scatter(
        goal[1], goal[0],
        color="red", s=120, label="Goal"
    )

    plt.title("Autonomous UGV - A* Path Planning")
    plt.xlabel("Grid Column")
    plt.ylabel("Grid Row")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    os.makedirs("results", exist_ok=True)

    plt.savefig(
        "results/a_star_path_planning.png",
        dpi=300
    )

    plt.show()

    print("Simulation completed.")
    print("Figure saved in results/a_star_path_planning.png")
