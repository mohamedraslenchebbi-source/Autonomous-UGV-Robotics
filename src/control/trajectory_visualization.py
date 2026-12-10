
import matplotlib.pyplot as plt

from differential_drive import DifferentialDrive


def simulate_trajectory(left_speed, right_speed, duration=3.0, dt=0.05):

    robot = DifferentialDrive(
        wheel_radius=0.05,
        wheel_base=0.30
    )

    x_values = [robot.x]
    y_values = [robot.y]

    steps = int(duration / dt)

    for _ in range(steps):

        robot.update_position(
            omega_left=left_speed,
            omega_right=right_speed,
            dt=dt
        )

        x_values.append(robot.x)
        y_values.append(robot.y)

    return x_values, y_values


scenarios = {
    "Straight Motion": (5.0, 5.0),
    "Left Turn": (3.0, 5.0),
    "In-place Rotation": (-5.0, 5.0)
}

plt.figure(figsize=(10, 7))

for name, speeds in scenarios.items():

    x, y = simulate_trajectory(*speeds)

    plt.plot(x, y, linewidth=2, label=name)

    plt.scatter(x[0], y[0], marker="o", s=60)
    plt.scatter(x[-1], y[-1], marker="x", s=80)

plt.title("Autonomous UGV - Differential Drive Trajectories")
plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")

plt.axis("equal")
plt.grid(True)
plt.legend()

plt.tight_layout()
plt.savefig("results/differential_drive_trajectories.png", dpi=300)

plt.show()
