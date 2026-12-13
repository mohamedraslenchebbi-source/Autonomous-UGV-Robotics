
import numpy as np
import matplotlib.pyplot as plt

from particle_filter import ParticleFilter


# Simulation parameters
np.random.seed(42)

num_steps = 100
dt = 0.1

# True robot initial pose
true_x = 2.0
true_y = 2.0
true_theta = 0.0

# Initialize particle filter
particle_filter = ParticleFilter(
    num_particles=500,
    seed=42
)

particle_filter.initialize(
    x=2.5,
    y=2.5,
    theta=0.0,
    position_std=0.8,
    orientation_std=0.2
)

# Store trajectories
true_trajectory = []
estimated_trajectory = []

# Simulation loop
for step in range(num_steps):

    # Simulated robot motion
    distance = 0.05
    rotation = 0.01

    true_theta += rotation
    true_x += distance * np.cos(true_theta)
    true_y += distance * np.sin(true_theta)

    # Particle prediction
    particle_filter.predict(
        distance=distance,
        rotation=rotation
    )

    # Simulated position measurement
    measured_x = true_x + np.random.normal(0, 0.2)
    measured_y = true_y + np.random.normal(0, 0.2)

    # Particle measurement likelihood
    errors = np.sqrt(
        (particle_filter.particles[:, 0] - measured_x) ** 2
        + (particle_filter.particles[:, 1] - measured_y) ** 2
    )

    likelihoods = np.exp(
        -0.5 * (errors / 0.3) ** 2
    )

    particle_filter.weights *= likelihoods

    total_weight = np.sum(particle_filter.weights)

    if total_weight > 0 and np.isfinite(total_weight):
        particle_filter.weights /= total_weight
    else:
        particle_filter.weights.fill(
            1.0 / particle_filter.num_particles
        )

    # Resampling
    particle_filter.resample()

    # Estimate robot position
    estimated_pose = particle_filter.estimate_pose()

    estimated_x = estimated_pose[0]
    estimated_y = estimated_pose[1]
    estimated_theta = estimated_pose[2]
    true_trajectory.append([true_x, true_y])
    estimated_trajectory.append([estimated_x, estimated_y])


# Convert trajectories to arrays
true_trajectory = np.array(true_trajectory)
estimated_trajectory = np.array(estimated_trajectory)


# Calculate localization error
errors = np.linalg.norm(
    true_trajectory - estimated_trajectory,
    axis=1
)

rmse = np.sqrt(np.mean(errors ** 2))
mean_error = np.mean(errors)
final_error = errors[-1]

print(f"Position RMSE: {rmse:.4f} m")
print(f"Mean localization error: {mean_error:.4f} m")
print(f"Final localization error: {final_error:.4f} m")


# Visualization
plt.figure(figsize=(10, 8))

plt.scatter(
    particle_filter.particles[:, 0],
    particle_filter.particles[:, 1],
    s=8,
    alpha=0.4,
    label="Particles"
)

plt.plot(
    true_trajectory[:, 0],
    true_trajectory[:, 1],
    label="True Trajectory",
    linewidth=2
)

plt.plot(
    estimated_trajectory[:, 0],
    estimated_trajectory[:, 1],
    label="Estimated Trajectory",
    linewidth=2
)

plt.scatter(
    true_trajectory[-1, 0],
    true_trajectory[-1, 1],
    marker="*",
    s=180,
    label="Final True Position"
)

# Estimated robot orientation
estimated_theta = particle_filter.estimate_pose()[2]

plt.arrow(
    estimated_trajectory[-1, 0],
    estimated_trajectory[-1, 1],
    0.5 * np.cos(estimated_theta),
    0.5 * np.sin(estimated_theta),
    head_width=0.15,
    label="Estimated Orientation"
)

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("Monte Carlo Localization - Particle Filter")
plt.grid(True)
plt.axis("equal")
plt.legend()
plt.tight_layout()

plt.savefig(
    "results/mcl_simulation.png",
    dpi=300
)

plt.show()

print("Monte Carlo Localization simulation completed.")
print("Final true position:",
      true_trajectory[-1])
print("Final estimated position:",
      estimated_trajectory[-1])

print(
    "Estimated orientation:",
    f"{np.degrees(estimated_theta):.2f} degrees"
)
