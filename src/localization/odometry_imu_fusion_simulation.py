
import numpy as np
import matplotlib.pyplot as plt

from wheel_odometry import WheelOdometry
from imu_sensor import IMUSensor
from odometry_imu_fusion import OdometryIMUFusion


# Simulation parameters
dt = 0.1
duration = 20
time = np.arange(0, duration, dt)

# Initialize sensors and fusion
odometry = WheelOdometry(0.1, 0.5)
imu = IMUSensor(bias=0.01, noise_std=0.02)
fusion = OdometryIMUFusion(0.1, 0.5, alpha=0.98)

wheel_angles = []
imu_angles = []
fused_angles = []
true_angles = []

true_orientation = 0.0
imu_orientation = 0.0

for t in time:

    # Simulated robot motion
    if t < 7:
        left_speed, right_speed = 3.0, 3.0
    elif t < 14:
        left_speed, right_speed = 3.0, 5.0
    else:
        left_speed, right_speed = 5.0, 3.0

    # True angular velocity
    true_angular_velocity = (
        0.1 * (right_speed - left_speed) / 0.5
    )

    true_orientation += true_angular_velocity * dt

    # Wheel odometry
    _, _, wheel_theta = odometry.update(
        left_speed, right_speed, dt
    )

    # IMU gyroscope
    imu_measurement = imu.read_gyroscope(
        true_angular_velocity
    )
    imu_orientation += imu_measurement * dt

    # Fusion system
    _, _, fused_theta = fusion.update(
        left_speed, right_speed, dt
    )

    wheel_angles.append(np.degrees(wheel_theta))
    imu_angles.append(np.degrees(imu_orientation))
    fused_angles.append(np.degrees(fused_theta))
    true_angles.append(np.degrees(true_orientation))


# Plot orientation comparison
plt.figure(figsize=(11, 6))

plt.plot(time, true_angles, label="True Orientation", linewidth=2)
plt.plot(time, wheel_angles, label="Wheel Odometry", alpha=0.8)
plt.plot(time, imu_angles, label="IMU Gyroscope", alpha=0.8)
plt.plot(time, fused_angles, label="Odometry + IMU Fusion", linewidth=2)

plt.xlabel("Time (s)")
plt.ylabel("Orientation (degrees)")
plt.title("UGV Localization - Odometry and IMU Fusion")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.savefig(
    "results/odometry_imu_fusion.png",
    dpi=300
)

plt.close()

print("Odometry + IMU fusion simulation completed.")
print(f"True orientation: {true_angles[-1]:.2f} degrees")
print(f"Wheel orientation: {wheel_angles[-1]:.2f} degrees")
print(f"IMU orientation: {imu_angles[-1]:.2f} degrees")
print(f"Fused orientation: {fused_angles[-1]:.2f} degrees")
