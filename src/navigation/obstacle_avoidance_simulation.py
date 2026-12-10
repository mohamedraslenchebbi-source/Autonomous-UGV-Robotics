
import math
import matplotlib.pyplot as plt

# ==========================================
# ENVIRONMENT
# ==========================================

start = (0.0, 0.0)
target = (5.0, 0.0)

obstacle = (2.5, 0.0)
obstacle_radius = 0.6
safe_distance = 0.9

# Inflated obstacle radius
avoidance_radius = obstacle_radius + safe_distance

# ==========================================
# TANGENT POINT CALCULATION
# ==========================================

def tangent_angle(point, center, radius, upper=True):
    dx = point[0] - center[0]
    dy = point[1] - center[1]

    distance = math.hypot(dx, dy)

    if distance <= radius:
        raise ValueError("Start or target is inside the safety zone.")

    base_angle = math.atan2(dy, dx)
    offset = math.acos(radius / distance)

    if upper:
        return base_angle - offset if dx < 0 else base_angle + offset

    return base_angle + offset if dx < 0 else base_angle - offset


# Upper tangent points
start_angle = tangent_angle(
    start, obstacle, avoidance_radius, upper=True
)

target_angle = tangent_angle(
    target, obstacle, avoidance_radius, upper=True
)

start_tangent = (
    obstacle[0] + avoidance_radius * math.cos(start_angle),
    obstacle[1] + avoidance_radius * math.sin(start_angle)
)

target_tangent = (
    obstacle[0] + avoidance_radius * math.cos(target_angle),
    obstacle[1] + avoidance_radius * math.sin(target_angle)
)

# ==========================================
# BUILD AVOIDANCE PATH
# ==========================================

path = [start, start_tangent]

# Follow the upper arc around the safety boundary
number_of_arc_points = 40

for i in range(1, number_of_arc_points + 1):
    angle = start_angle + (
        target_angle - start_angle
    ) * i / number_of_arc_points

    point = (
        obstacle[0] + avoidance_radius * math.cos(angle),
        obstacle[1] + avoidance_radius * math.sin(angle)
    )

    path.append(point)

path.append(target)

# ==========================================
# SIMULATE ROBOT MOVEMENT ALONG PATH
# ==========================================

trajectory_x = []
trajectory_y = []

step_size = 0.04

for segment in range(len(path) - 1):
    x1, y1 = path[segment]
    x2, y2 = path[segment + 1]

    distance = math.hypot(x2 - x1, y2 - y1)
    steps = max(1, math.ceil(distance / step_size))

    for i in range(steps):
        t = i / steps

        x = x1 + t * (x2 - x1)
        y = y1 + t * (y2 - y1)

        trajectory_x.append(x)
        trajectory_y.append(y)

trajectory_x.append(target[0])
trajectory_y.append(target[1])

# ==========================================
# VISUALIZATION
# ==========================================

fig, ax = plt.subplots(figsize=(11, 7))

ax.plot(
    trajectory_x,
    trajectory_y,
    linewidth=2.5,
    label="UGV planned trajectory"
)

ax.scatter(*start, color="green", s=100, label="Start")
ax.scatter(*target, color="blue", s=100, label="Target")

ax.add_patch(plt.Circle(
    obstacle,
    obstacle_radius,
    color="red",
    alpha=0.5,
    label="Obstacle"
))

ax.add_patch(plt.Circle(
    obstacle,
    avoidance_radius,
    fill=False,
    color="red",
    linestyle="--",
    label="Safety zone"
))

ax.scatter(
    *start_tangent,
    color="orange",
    marker="x",
    s=80,
    label="Entry tangent"
)

ax.scatter(
    *target_tangent,
    color="purple",
    marker="x",
    s=80,
    label="Exit tangent"
)

ax.set_title("Autonomous UGV - Geometric Obstacle Avoidance")
ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")
ax.axis("equal")
ax.grid(True)
ax.legend()
plt.tight_layout()

plt.savefig(
    "results/obstacle_avoidance_simulation.png",
    dpi=300
)

plt.show()

print("Obstacle avoidance simulation completed.")
print(f"Final position: ({trajectory_x[-1]:.2f}, {trajectory_y[-1]:.2f})")
print(
    f"Distance to target: "
    f"{math.hypot(target[0]-trajectory_x[-1], target[1]-trajectory_y[-1]):.3f} m"
)
