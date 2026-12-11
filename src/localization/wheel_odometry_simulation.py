
import matplotlib.pyplot as plt

from wheel_odometry import WheelOdometry


# Simulation parameters
dt = 0.1
duration = 20
steps = int(duration / dt)

odometry = WheelOdometry(
    wheel_radius=0.1,
    wheel_base=0.5
)

# Store trajectory
x_positions = []
y_positions = []

for i in range(steps):

    # Phase 1: Straight motion
    if i < 70:
        left_speed = 5.0
        right_speed = 5.0

    # Phase 2: Left turn
    elif i < 140:
        left_speed = 3.0
        right_speed = 5.0

    # Phase 3: Right turn
    else:
        left_speed = 5.0
        right_speed = 3.0

    x, y, theta = odometry.update(
        left_speed,
        right_speed,
        dt
    )

    x_positions.append(x)
    y_positions.append(y)


# Plot trajectory
plt.figure(figsize=(10, 7))

plt.plot(
    x_positions,
    y_positions,
    label="UGV Estimated Trajectory",
    linewidth=2
)

plt.scatter(
    x_positions[0],
    y_positions[0],
    color="green",
    label="Start",
    s=80
)

plt.scatter(
    x_positions[-1],
    y_positions[-1],
    color="red",
    label="End",
    s=80
)

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("UGV Wheel Odometry - Trajectory Simulation")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    "results/wheel_odometry_simulation.png",
    dpi=300
)

plt.show()

print("Wheel odometry simulation completed.")
print(f"Final X position: {x_positions[-1]:.3f} m")
print(f"Final Y position: {y_positions[-1]:.3f} m")
print(f"Final orientation: {theta:.3f} rad")
