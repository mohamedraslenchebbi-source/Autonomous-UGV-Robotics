import numpy as np


class SensorFusion:
    def __init__(self, process_noise=0.01, measurement_noise=1.0):
        self.state = np.zeros((2, 1))
        self.covariance = np.eye(2)

        self.process_noise = process_noise
        self.measurement_noise = measurement_noise

    def predict(self, velocity, dt):
        F = np.array([
            [1, dt],
            [0, 1]
        ])

        B = np.array([
            [0.5 * dt**2],
            [dt]
        ])

        acceleration = velocity

        self.state = F @ self.state + B * acceleration

        Q = np.eye(2) * self.process_noise
        self.covariance = (
            F @ self.covariance @ F.T + Q
        )

        return self.state[0, 0]

    def update(self, gps_position):
        H = np.array([[1, 0]])
        R = np.array([[self.measurement_noise]])

        innovation = gps_position - (H @ self.state)[0, 0]

        S = H @ self.covariance @ H.T + R
        K = self.covariance @ H.T @ np.linalg.inv(S)

        self.state = self.state + K * innovation

        I = np.eye(2)
        self.covariance = (
            (I - K @ H) @ self.covariance
        )

        return self.state[0, 0]


if __name__ == "__main__":
    fusion = SensorFusion()

    estimated_position = fusion.predict(
        velocity=1.0,
        dt=0.1
    )

    estimated_position = fusion.update(
        gps_position=0.12
    )

    print("Estimated position:", estimated_position)