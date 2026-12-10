
import math


class DifferentialDrive:

    def __init__(self, wheel_radius, wheel_base):
        self.r = wheel_radius
        self.L = wheel_base

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

    def forward_kinematics(self, omega_left, omega_right):

        v_left = self.r * omega_left
        v_right = self.r * omega_right

        linear_velocity = (v_right + v_left) / 2
        angular_velocity = (v_right - v_left) / self.L

        return linear_velocity, angular_velocity

    def update_position(self, omega_left, omega_right, dt):

        v, omega = self.forward_kinematics(
            omega_left, omega_right
        )

        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += omega * dt

        return self.x, self.y, self.theta



if __name__ == "__main__":

    scenarios = {
        "Straight Motion": (5.0, 5.0),
        "Left Turn": (3.0, 5.0),
        "In-place Rotation": (-5.0, 5.0)
    }

    for name, (left_speed, right_speed) in scenarios.items():

        robot = DifferentialDrive(
            wheel_radius=0.05,
            wheel_base=0.30
        )

        print(f"\n--- {name} ---")

        for step in range(10):
            robot.update_position(
                omega_left=left_speed,
                omega_right=right_speed,
                dt=0.1
            )

        print(f"Final X: {robot.x:.3f} m")
        print(f"Final Y: {robot.y:.3f} m")
        print(f"Orientation: {robot.theta:.3f} rad")
        print(f"Orientation: {math.degrees(robot.theta):.2f} degrees")
