
import unittest

from a_star import AStarPlanner


class TestAStarPlanner(unittest.TestCase):

    def test_path_exists(self):
        grid = [[0 for _ in range(5)] for _ in range(5)]

        planner = AStarPlanner(grid)
        path = planner.plan((0, 0), (4, 4))

        self.assertIsNotNone(path)
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (4, 4))

    def test_path_avoids_obstacles(self):
        grid = [[0 for _ in range(5)] for _ in range(5)]
        grid[1][1] = 1
        grid[1][2] = 1
        grid[1][3] = 1

        planner = AStarPlanner(grid)
        path = planner.plan((0, 0), (4, 4))

        self.assertIsNotNone(path)

        for row, col in path:
            self.assertEqual(grid[row][col], 0)

    def test_no_path_exists(self):
        grid = [
            [0, 1, 0],
            [0, 1, 0],
            [0, 1, 0]
        ]

        planner = AStarPlanner(grid)
        path = planner.plan((0, 0), (0, 2))

        self.assertIsNone(path)


if __name__ == "__main__":
    unittest.main()
