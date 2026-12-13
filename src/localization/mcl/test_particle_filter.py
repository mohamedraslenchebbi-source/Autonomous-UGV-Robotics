
import unittest
import numpy as np

from particle_filter import ParticleFilter


class TestParticleFilter(unittest.TestCase):

    def setUp(self):
        self.filter = ParticleFilter(num_particles=500)

    def test_particle_count(self):
        self.assertEqual(self.filter.particles.shape, (500, 3))

    def test_initialization(self):
        self.filter.initialize(5.0, 6.0, 0.5)

        self.assertAlmostEqual(
            np.mean(self.filter.particles[:, 0]), 5.0, delta=0.1
        )
        self.assertAlmostEqual(
            np.mean(self.filter.particles[:, 1]), 6.0, delta=0.1
        )

    def test_weights_are_normalized(self):
        self.filter.initialize(5.0, 6.0, 0.5)

        self.assertAlmostEqual(np.sum(self.filter.weights), 1.0)

    def test_prediction_moves_particles(self):
        self.filter.initialize(
            5.0, 6.0, 0.0,
            position_std=0.0,
            orientation_std=0.0
        )

        initial_x = self.filter.particles[:, 0].copy()

        self.filter.predict(
            distance=1.0,
            rotation=0.0,
            distance_noise=0.0,
            rotation_noise=0.0
        )

        self.assertTrue(
            np.all(self.filter.particles[:, 0] > initial_x)
        )

    def test_angles_stay_in_valid_range(self):
        self.filter.initialize(5.0, 6.0, 3.0)

        self.filter.predict(distance=0.0, rotation=1.0)

        self.assertTrue(np.all(self.filter.particles[:, 2] >= -np.pi))
        self.assertTrue(np.all(self.filter.particles[:, 2] <= np.pi))

    def test_weights_update(self):
        self.filter.initialize(5.0, 6.0, 0.0)

        expected_distances = np.full(500, 8.0)
        expected_distances[0] = 5.0
        expected_distances[1] = 8.0
        expected_distances[2] = 10.0

        self.filter.update_weights(
            measured_distance=5.0,
            expected_distances=expected_distances,
            measurement_noise=0.5
        )

        self.assertGreater(
            self.filter.weights[0],
            self.filter.weights[1]
        )

    def test_updated_weights_are_normalized(self):
        self.filter.initialize(5.0, 6.0, 0.0)

        expected_distances = np.full(500, 6.0)
        expected_distances[0] = 5.0
        expected_distances[1] = 6.0
        expected_distances[2] = 7.0

        self.filter.update_weights(
            measured_distance=5.0,
            expected_distances=expected_distances
        )

        self.assertAlmostEqual(np.sum(self.filter.weights), 1.0)

    def test_weights_fallback_when_likelihoods_underflow(self):
        self.filter.initialize(5.0, 6.0, 0.0)

        self.filter.update_weights(
            measured_distance=1000.0,
            expected_distances=np.zeros(500),
            measurement_noise=0.01
        )

        self.assertAlmostEqual(np.sum(self.filter.weights), 1.0)

        self.assertTrue(
            np.allclose(
                self.filter.weights,
                np.ones(500) / 500
            )
        )
    
    def test_resampling_resets_weights(self):

        self.filter.initialize(5.0, 6.0, 0.0)

        self.filter.weights = np.zeros(500)
        self.filter.weights[0] = 1.0

        self.filter.resample()

        self.assertTrue(
            np.allclose(
                self.filter.weights,
                np.ones(500) / 500
            )
        )

    def test_resampling_preserves_particle_count(self):

        self.filter.initialize(5.0, 6.0, 0.0)

        self.filter.resample()

        self.assertEqual(
            self.filter.particles.shape,
            (500, 3)
        )
    
    def test_estimate_pose(self):

        self.filter.initialize(
            5.0, 6.0, 0.5,
            position_std=0.0,
            orientation_std=0.0
        )

        pose = self.filter.estimate_pose()

        self.assertEqual(pose.shape, (3,))
        self.assertAlmostEqual(pose[0], 5.0)
        self.assertAlmostEqual(pose[1], 6.0)
        self.assertAlmostEqual(pose[2], 0.5)

    def test_estimate_pose_handles_angle_wraparound(self):

        self.filter.particles[:, 2] = np.pi - 0.1
        self.filter.particles[0::2, 2] = -np.pi + 0.1

        pose = self.filter.estimate_pose()

        self.assertAlmostEqual(abs(pose[2]), np.pi, delta=0.02)



if __name__ == "__main__":
    unittest.main()
