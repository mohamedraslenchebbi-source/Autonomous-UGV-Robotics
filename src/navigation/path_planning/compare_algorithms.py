import os
import sys
import time

import matplotlib.pyplot as plt
import numpy as np

from a_star import AStarPlanner
from dijkstra import DijkstraPlanner


# Add project directory to Python path
sys.path.insert(
    0,
    os.path.dirname(os.path.abspath(__file__))
)

# Create a 20x20 occupancy grid
grid = np.zeros((20, 20), dtype=int)

# Add obstacles
grid[5:15, 8] = 1
grid[5, 8:15] = 1
grid[14, 8:15] = 1

start = (2, 2)
goal = (17, 17)

# Initialize planners
dijkstra = DijkstraPlanner(grid.tolist())
astar = AStarPlanner(grid.tolist())

# Run Dijkstra
start_time = time.perf_counter()
dijkstra_result = dijkstra.plan(start, goal)
dijkstra_time = time.perf_counter() - start_time

# Run A*
start_time = time.perf_counter()
astar_path = astar.plan(start, goal)
astar_time = time.perf_counter() - start_time

# Calculate path costs
def calculate_path_cost(path):
    cost = 0

    for i in range(1, len(path)):
        dr = abs(path[i][0] - path[i - 1][0])
        dc = abs(path[i][1] - path[i - 1][1])

        cost += np.sqrt(2) if dr == 1 and dc == 1 else 1

    return cost


if dijkstra_result is None or astar_path is None:
    print("No path found!")
    sys.exit()

dijkstra_path, dijkstra_cost, dijkstra_explored = dijkstra_result

astar_cost = calculate_path_cost(astar_path)


# Benchmark: run each algorithm 100 times
num_runs = 100

dijkstra_times = []
astar_times = []

for _ in range(num_runs):

    # Benchmark Dijkstra
    planner = DijkstraPlanner(grid.tolist())

    start_time = time.perf_counter()
    planner.plan(start, goal)
    dijkstra_times.append(time.perf_counter() - start_time)

    # Benchmark A*
    planner = AStarPlanner(grid.tolist())

    start_time = time.perf_counter()
    planner.plan(start, goal)
    astar_times.append(time.perf_counter() - start_time)

# Calculate average execution times
dijkstra_avg = np.mean(dijkstra_times) * 1000
astar_avg = np.mean(astar_times) * 1000

# Calculate standard deviations
dijkstra_std = np.std(dijkstra_times) * 1000
astar_std = np.std(astar_times) * 1000

# Print comparison
print("\n===== DIJKSTRA vs A* COMPARISON =====")

print("\nDijkstra:")
print("Path cost:", round(dijkstra_cost, 2))
print("Explored nodes:", dijkstra_explored)
print("Average execution time (100 runs):", round(dijkstra_avg, 4), "ms")
print("Standard deviation:", round(dijkstra_std, 4), "ms")

print("\nA*:")
print("Path cost:", round(astar_cost, 2))
print("Path nodes:", len(astar_path))
print("Explored nodes:", astar.explored_nodes)
print("Average execution time (100 runs):", round(astar_avg, 4), "ms")
print("Standard deviation:", round(astar_std, 4), "ms")

# Visualization
fig, axes = plt.subplots(1, 2, figsize=(14, 7))

for ax, path, title in [
    (axes[0], dijkstra_path, "Dijkstra Path Planning"),
    (axes[1], astar_path, "A* Path Planning")
]:

    ax.imshow(grid, cmap="Greys", origin="upper")

    path_rows = [p[0] for p in path]
    path_cols = [p[1] for p in path]

    ax.plot(
        path_cols,
        path_rows,
        color="orange",
        linewidth=2.5,
        label="Planned Path"
    )

    ax.scatter(
        start[1], start[0],
        color="green", s=120, label="Start"
    )

    ax.scatter(
        goal[1], goal[0],
        color="red", s=120, label="Goal"
    )

    ax.set_title(title)
    ax.set_xlabel("Grid Column")
    ax.set_ylabel("Grid Row")
    ax.grid(True)
    ax.legend()

plt.suptitle("Autonomous UGV - Dijkstra vs A*")

plt.tight_layout()

os.makedirs("results", exist_ok=True)

plt.savefig(
    "results/dijkstra_vs_astar.png",
    dpi=300
)

plt.show()

print("\nComparison completed.")
print("Figure saved in results/dijkstra_vs_astar.png")

# Performance comparison visualization
fig, axes = plt.subplots(1, 2, figsize=(12, 5))

# Explored nodes
axes[0].bar(
    ["Dijkstra", "A*"],
    [dijkstra_explored, astar.explored_nodes]
)
axes[0].set_title("Explored Nodes")
axes[0].set_ylabel("Number of Nodes")
axes[0].grid(axis="y", alpha=0.3)

# Average execution time
axes[1].bar(
    ["Dijkstra", "A*"],
    [dijkstra_avg, astar_avg]
)
axes[1].set_title("Average Execution Time (100 Runs)")
axes[1].set_ylabel("Time (ms)")
axes[1].grid(axis="y", alpha=0.3)

plt.suptitle("Dijkstra vs A* - Performance Comparison")
plt.tight_layout()

plt.savefig(
    "results/algorithm_performance_comparison.png",
    dpi=300
)

plt.show()

print("Performance comparison saved successfully.")
