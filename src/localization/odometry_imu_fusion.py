
import math

from wheel_odometry import WheelOdometry
from imu_sensor import IMUSensor


class OdometryIMUFusion:

    def __init__(self, wheel_radius, wheel_base, alpha=0.98):

        self.odometry = WheelOdometry(wheel_radius, wheel_base)
        self.imu = IMUSensor()

        self.alpha = alpha
        self.imu_orientation = 0.0
        self.fused_orientation = 0.0

    def update(self, left_velocity, right_velocity, dt):

        # Wheel odometry estimation
        x, y, wheel_theta = self.odometry.update(
            left_velocity,
            right_velocity,
            dt
        )

        # Angular velocity from wheel encoders
        angular_velocity = (
            self.odometry.r
            * (right_velocity - left_velocity)
            / self.odometry.L
        )

        # Gyroscope measurement
        imu_measurement = self.imu.read_gyroscope(
            angular_velocity
        )

        # Integrate gyroscope measurement
        self.imu_orientation += imu_measurement * dt

        # Recursive complementary filter
        self.fused_orientation = (
            self.alpha * (
                self.fused_orientation + imu_measurement * dt
            )
            + (1 - self.alpha) * wheel_theta
        )

        return x, y, self.fused_orientation


if __name__ == "__main__":

    fusion = OdometryIMUFusion(0.1, 0.5)

    for _ in range(10):
        result = fusion.update(3.0, 5.0, 0.1)

    print("===== ODOMETRY + IMU FUSION =====")
    print(f"X position: {result[0]:.3f} m")
    print(f"Y position: {result[1]:.3f} m")
    print(
        f"Fused orientation: "
        f"{math.degrees(result[2]):.2f} degrees"
    )
