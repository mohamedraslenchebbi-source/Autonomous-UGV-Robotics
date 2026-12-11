
import numpy as np


class IMUSensor:

    def __init__(self, bias=0.01, noise_std=0.02):
        self.bias = bias
        self.noise_std = noise_std

        self.rng = np.random.default_rng(42)

    def read_gyroscope(self, true_angular_velocity):

        # Simulate measurement noise
        noise = self.rng.normal(0, self.noise_std)

        # Simulated gyroscope measurement
        measured_velocity = (
            true_angular_velocity
            + self.bias
            + noise
        )

        return measured_velocity


if __name__ == "__main__":

    imu = IMUSensor(
        bias=0.01,
        noise_std=0.02
    )

    true_angular_velocity = 0.5

    print("===== IMU SENSOR SIMULATION =====")

    for i in range(10):

        measurement = imu.read_gyroscope(
            true_angular_velocity
        )

        print(
            f"Measurement {i + 1}: "
            f"{measurement:.4f} rad/s"
        )
