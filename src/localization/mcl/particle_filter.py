import numpy as np


class ParticleFilter:

    def __init__(self, num_particles=500, seed=42):
        self.num_particles = num_particles
        self.rng = np.random.default_rng(seed)
        self.particles = np.zeros((num_particles, 3))
        self.weights = np.ones(num_particles) / num_particles

    def initialize(self, x, y, theta, position_std=0.5,
                   orientation_std=0.1):

        self.particles[:, 0] = self.rng.normal(
            x, position_std, self.num_particles
        )
        self.particles[:, 1] = self.rng.normal(
            y, position_std, self.num_particles
        )
        self.particles[:, 2] = self.rng.normal(
            theta, orientation_std, self.num_particles
        )

        self.particles[:, 2] = (
            self.particles[:, 2] + np.pi
        ) % (2 * np.pi) - np.pi

        self.weights.fill(1.0 / self.num_particles)

    def predict(self, distance, rotation,
                distance_noise=0.05, rotation_noise=0.02):

        noisy_distance = self.rng.normal(
            distance, distance_noise, self.num_particles
        )
        noisy_rotation = self.rng.normal(
            rotation, rotation_noise, self.num_particles
        )

        self.particles[:, 2] += noisy_rotation
        self.particles[:, 0] += (
            noisy_distance * np.cos(self.particles[:, 2])
        )
        self.particles[:, 1] += (
            noisy_distance * np.sin(self.particles[:, 2])
        )

        self.particles[:, 2] = (
            self.particles[:, 2] + np.pi
        ) % (2 * np.pi) - np.pi

    def update_weights(self, measured_distance, expected_distances,
                       measurement_noise=0.5):

        errors = measured_distance - expected_distances

        likelihoods = np.exp(
            -0.5 * (errors / measurement_noise) ** 2
        )

        self.weights *= likelihoods
        total_weight = np.sum(self.weights)

        if total_weight == 0 or not np.isfinite(total_weight):
            self.weights.fill(1.0 / self.num_particles)
        else:
            self.weights /= total_weight

    def update_lidar_weights(self, measured_ranges, lidar_model,
                             measurement_noise=0.5):

        for i, particle in enumerate(self.particles):

            expected_ranges = lidar_model.predict_scan(particle)
            errors = measured_ranges - expected_ranges

            likelihoods = np.exp(
                -0.5 * (errors / measurement_noise) ** 2
            )

            self.weights[i] *= np.mean(likelihoods)

        total_weight = np.sum(self.weights)

        if total_weight == 0 or not np.isfinite(total_weight):
            self.weights.fill(1.0 / self.num_particles)
        else:
            self.weights /= total_weight

    def resample(self):

        indices = self.rng.choice(
            self.num_particles,
            size=self.num_particles,
            replace=True,
            p=self.weights
        )

        self.particles = self.particles[indices].copy()
        self.weights.fill(1.0 / self.num_particles)

    def estimate_pose(self):

        x = np.average(self.particles[:, 0], weights=self.weights)
        y = np.average(self.particles[:, 1], weights=self.weights)

        sin_theta = np.average(
            np.sin(self.particles[:, 2]), weights=self.weights
        )
        cos_theta = np.average(
            np.cos(self.particles[:, 2]), weights=self.weights
        )

        theta = np.arctan2(sin_theta, cos_theta)

        return np.array([x, y, theta])