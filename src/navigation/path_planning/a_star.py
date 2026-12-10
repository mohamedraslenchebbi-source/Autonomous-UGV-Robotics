
import heapq
import math


class AStarPlanner:
    def __init__(self, grid):
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0])

    def heuristic(self, a, b):
        return math.sqrt(
            (a[0] - b[0]) ** 2 +
            (a[1] - b[1]) ** 2
        )

    def get_neighbors(self, node):
        directions = [
            (-1, 0), (1, 0),
            (0, -1), (0, 1),
            (-1, -1), (-1, 1),
            (1, -1), (1, 1)
        ]

        neighbors = []

        for dr, dc in directions:
            row = node[0] + dr
            col = node[1] + dc

            if not (
                0 <= row < self.rows
                and 0 <= col < self.cols
                and self.grid[row][col] == 0
            ):
                continue

            # Prevent diagonal movement through obstacle corners
            if dr != 0 and dc != 0:
                if (
                    self.grid[node[0] + dr][node[1]] == 1
                    or self.grid[node[0]][node[1] + dc] == 1
                ):
                    continue

            neighbors.append((row, col))

        return neighbors

    def plan(self, start, goal):
        if not self.is_valid(start) or not self.is_valid(goal):
            return None

        open_set = [(0, start)]
        came_from = {}

        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal:
                path = [current]

                while current in came_from:
                    current = came_from[current]
                    path.append(current)

                return path[::-1]

            for neighbor in self.get_neighbors(current):
                step_cost = math.sqrt(2) if (
                    neighbor[0] != current[0]
                    and neighbor[1] != current[1]
                ) else 1

                tentative_g = g_score[current] + step_cost

                if tentative_g < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = (
                        tentative_g + self.heuristic(neighbor, goal)
                    )

                    heapq.heappush(
                        open_set,
                        (f_score[neighbor], neighbor)
                    )

        return None

    def is_valid(self, node):
        row, col = node

        return (
            0 <= row < self.rows
            and 0 <= col < self.cols
            and self.grid[row][col] == 0
        )
