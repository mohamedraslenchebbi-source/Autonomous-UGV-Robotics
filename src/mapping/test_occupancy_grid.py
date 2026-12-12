
import unittest

from occupancy_grid import OccupancyGrid


class TestOccupancyGrid(unittest.TestCase):

    def setUp(self):
        self.map = OccupancyGrid(
            width=10,
            height=10,
            resolution=0.5
        )

    def test_initial_grid_is_unknown(self):
        self.assertTrue(
            (self.map.grid == OccupancyGrid.UNKNOWN).all()
        )

    def test_set_free_cell(self):
        self.map.set_cell(2, 3, OccupancyGrid.FREE)

        self.assertEqual(
            self.map.get_cell(2, 3),
            OccupancyGrid.FREE
        )

    def test_set_occupied_cell(self):
        self.map.set_cell(4, 5, OccupancyGrid.OCCUPIED)

        self.assertEqual(
            self.map.get_cell(4, 5),
            OccupancyGrid.OCCUPIED
        )

    def test_invalid_coordinates(self):
        result = self.map.set_cell(15, 15, OccupancyGrid.FREE)

        self.assertFalse(result)
        self.assertIsNone(self.map.get_cell(15, 15))

    def test_invalid_state(self):
        with self.assertRaises(ValueError):
            self.map.set_cell(2, 2, 5)

    def test_get_map_returns_copy(self):
        copied_map = self.map.get_map()
        copied_map[0, 0] = OccupancyGrid.FREE

        self.assertEqual(
            self.map.get_cell(0, 0),
            OccupancyGrid.UNKNOWN
        )


if __name__ == "__main__":
    unittest.main()
