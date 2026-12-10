import numpy as np
import matplotlib.pyplot as plt

from sensor_fusion import SensorFusion

# Simulation parameters
dt = 0.1
duration = 20
time = np.arange(0, duration, dt)

# Simulated real motion
true_position = 0.5 * time

# Simulated noisy GPS measurements
np.random.seed(42)
gps_measurements = (
    true_position + np.random.normal(0, 0.8, len(time))
)

# Sensor fusion
fusion = SensorFusion(
    process_noise=0.01,
    measurement_noise=0.64
)

# Initial velocity: 0.5 m/s
fusion.state[1, 0] = 0.5

estimated_positions = []

for i in range(len(time)):
    fusion.predict(
        velocity=0.0,
        dt=dt
    )

    estimate = fusion.update(
        gps_measurements[i]
    )

    estimated_positions.append(estimate)

# Visualization
plt.figure(figsize=(11, 6))

plt.plot(
    time,
    true_position,
    label="True Position",
    linewidth=2
)

plt.scatter(
    time,
    gps_measurements,
    label="GPS Measurements",
    s=12,
    alpha=0.4
)

plt.plot(
    time,
    estimated_positions,
    label="Kalman Filter Estimate",
    linewidth=2
)

plt.xlabel("Time (s)")
plt.ylabel("Position (m)")
plt.title("UGV Sensor Fusion - Kalman Filter")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    "results/sensor_fusion_simulation.png",
    dpi=300
)

plt.show()

print("Sensor fusion simulation completed.")
print(f"Final true position: {true_position[-1]:.2f} m")
print(f"Final estimated position: {estimated_positions[-1]:.2f} m")