
import math


class ObstacleAvoidance:
    def __init__(self, safe_distance=0.5):
        self.safe_distance = safe_distance

    def detect_obstacle(self, robot_position, obstacle_position):
        dx = obstacle_position[0] - robot_position[0]
        dy = obstacle_position[1] - robot_position[1]

        distance = math.sqrt(dx**2 + dy**2)

        return distance < self.safe_distance

    def choose_direction(self, robot_position, obstacle_position):
        dx = obstacle_position[0] - robot_position[0]
        dy = obstacle_position[1] - robot_position[1]

        if dy >= 0:
            return "RIGHT"
        else:
            return "LEFT"


if __name__ == "__main__":
    avoidance = ObstacleAvoidance(safe_distance=0.5)

    robot = (0.0, 0.0)
    obstacle = (0.3, 0.2)

    detected = avoidance.detect_obstacle(robot, obstacle)

    print("Obstacle detected:", detected)

    if detected:
        direction = avoidance.choose_direction(robot, obstacle)
        print("Avoidance direction:", direction)
    else:
        print("Path is clear.")
