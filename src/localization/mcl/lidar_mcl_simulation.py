import numpy as np
import matplotlib.pyplot as plt

from particle_filter import ParticleFilter
from lidar_localization import LidarLocalization
from sys import path
from pathlib import Path

path.append(str(Path(__file__).resolve().parents[2] / "mapping"))

from lidar_sensor import LidarSensor


# Simulation parameters
MAP_SIZE = 40
RESOLUTION = 0.5
NUM_PARTICLES = 500
STEPS = 80

# Create a known occupancy map
world_map = np.zeros((MAP_SIZE, MAP_SIZE), dtype=int)

world_map[10:30, 20] = 1
world_map[10, 10:20] = 1
world_map[30, 20:35] = 1

# Initialize LiDAR
lidar = LidarSensor(
    max_range=8.0,
    num_rays=36,
    resolution=RESOLUTION
)

lidar_model = LidarLocalization(
    occupancy_map=world_map,
    resolution=RESOLUTION,
    max_range=8.0,
    num_rays=36
)

# Initialize particle filter
pf = ParticleFilter(
    num_particles=NUM_PARTICLES,
    seed=42
)

true_pose = np.array([5.0, 5.0, 0.0])

pf.initialize(
    x=5.5,
    y=5.5,
    theta=0.1,
    position_std=0.5,
    orientation_std=0.15
)

true_trajectory = []
estimated_trajectory = []

# Main simulation loop
for step in range(STEPS):

    # Robot motion
    distance = 0.08
    rotation = 0.015

    true_pose[2] += rotation
    true_pose[0] += distance * np.cos(true_pose[2])
    true_pose[1] += distance * np.sin(true_pose[2])

    true_trajectory.append(true_pose[:2].copy())

    # Particle prediction
    pf.predict(distance, rotation)

    # Simulated LiDAR measurement
    _, measured_ranges = lidar.scan(
        world_map,
        true_pose[0],
        true_pose[1],
        true_pose[2]
    )

    # Update particle weights using LiDAR
    pf.update_lidar_weights(
        measured_ranges,
        lidar_model,
        measurement_noise=0.5
    )

    # Resampling
    pf.resample()

    # Estimate robot pose
    estimated_pose = pf.estimate_pose()

    estimated_trajectory.append(
        estimated_pose[:2].copy()
    )


# Calculate localization error
true_trajectory = np.array(true_trajectory)
estimated_trajectory = np.array(estimated_trajectory)

errors = np.linalg.norm(
    true_trajectory - estimated_trajectory,
    axis=1
)

rmse = np.sqrt(np.mean(errors ** 2))
mean_error = np.mean(errors)
final_error = errors[-1]

print("LiDAR-Based Localization completed.")
print(f"Number of particles: {NUM_PARTICLES}")
print(f"Number of LiDAR rays: {lidar.num_rays}")
print(f"Position RMSE: {rmse:.4f} m")
print(f"Mean localization error: {mean_error:.4f} m")
print(f"Final localization error: {final_error:.4f} m")


# Visualization
plt.figure(figsize=(10, 8))

plt.imshow(
    world_map,
    cmap="gray_r",
    origin="lower",
    extent=[
        0, MAP_SIZE * RESOLUTION,
        0, MAP_SIZE * RESOLUTION
    ]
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
    linestyle="--"
)

plt.scatter(
    true_trajectory[-1, 0],
    true_trajectory[-1, 1],
    label="Final True Position"
)

plt.scatter(
    estimated_trajectory[-1, 0],
    estimated_trajectory[-1, 1],
    label="Final Estimated Position"
)

plt.xlabel("X Position (m)")
plt.ylabel("Y Position (m)")
plt.title("UGV LiDAR-Based Monte Carlo Localization")
plt.legend()
plt.grid(True)
plt.tight_layout()

plt.savefig(
    "results/lidar_mcl_simulation.png",
    dpi=300
)

plt.close()

print("Visualization saved successfully.")