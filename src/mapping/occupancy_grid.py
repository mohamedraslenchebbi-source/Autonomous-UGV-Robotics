
import numpy as np


class OccupancyGrid:

    UNKNOWN = -1
    FREE = 0
    OCCUPIED = 1

    def __init__(self, width, height, resolution):

        self.width = width
        self.height = height
        self.resolution = resolution

        # Initialize all cells as unknown
        self.grid = np.full(
            (height, width),
            self.UNKNOWN,
            dtype=int
        )

    def set_cell(self, x, y, state):

        if not self.is_valid(x, y):
            return False

        if state not in (
            self.UNKNOWN,
            self.FREE,
            self.OCCUPIED
        ):
            raise ValueError("Invalid occupancy state")

        self.grid[y, x] = state
        return True

    def get_cell(self, x, y):

        if not self.is_valid(x, y):
            return None

        return self.grid[y, x]

    def is_valid(self, x, y):

        return (
            0 <= x < self.width
            and 0 <= y < self.height
        )

    def get_map(self):

        return self.grid.copy()
