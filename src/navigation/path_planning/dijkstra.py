import heapq
import math


class DijkstraPlanner:

    def __init__(self, grid):
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0])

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

            # Prevent diagonal corner collisions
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
        distances = {start: 0}
        came_from = {}
        visited = set()

        while open_set:

            current_cost, current = heapq.heappop(open_set)

            if current in visited:
                continue

            visited.add(current)

            if current == goal:
                path = [current]

                while current in came_from:
                    current = came_from[current]
                    path.append(current)

                return path[::-1], current_cost, len(visited)

            for neighbor in self.get_neighbors(current):

                step_cost = math.sqrt(2) if (
                    neighbor[0] != current[0]
                    and neighbor[1] != current[1]
                ) else 1

                new_cost = current_cost + step_cost

                if new_cost < distances.get(neighbor, float("inf")):

                    distances[neighbor] = new_cost
                    came_from[neighbor] = current

                    heapq.heappush(
                        open_set,
                        (new_cost, neighbor)
                    )

        return None

    def is_valid(self, node):

        row, col = node

        return (
            0 <= row < self.rows
            and 0 <= col < self.cols
            and self.grid[row][col] == 0
        )