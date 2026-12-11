
import unittest

from imu_sensor import IMUSensor


class TestIMUSensor(unittest.TestCase):

    def test_measurement_without_noise_or_bias(self):
        imu = IMUSensor(bias=0.0, noise_std=0.0)

        measurement = imu.read_gyroscope(0.5)

        self.assertAlmostEqual(measurement, 0.5)

    def test_measurement_with_bias(self):
        imu = IMUSensor(bias=0.1, noise_std=0.0)

        measurement = imu.read_gyroscope(0.5)

        self.assertAlmostEqual(measurement, 0.6)

    def test_measurement_is_numeric(self):
        imu = IMUSensor()

        measurement = imu.read_gyroscope(0.5)

        self.assertIsInstance(measurement, float)


if __name__ == "__main__":
    unittest.main()
