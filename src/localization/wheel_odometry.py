
import math


class WheelOdometry:

    def __init__(self, wheel_radius, wheel_base):
        self.r = wheel_radius
        self.L = wheel_base

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

    def update(self, left_wheel_velocity, right_wheel_velocity, dt):

        # Linear velocities of both wheels
        v_left = self.r * left_wheel_velocity
        v_right = self.r * right_wheel_velocity

        # Robot linear and angular velocities
        linear_velocity = (v_right + v_left) / 2
        angular_velocity = (v_right - v_left) / self.L

        # Update robot orientation
        self.theta += angular_velocity * dt

        # Update robot position
        self.x += linear_velocity * math.cos(self.theta) * dt
        self.y += linear_velocity * math.sin(self.theta) * dt

        return self.x, self.y, self.theta


if __name__ == "__main__":

    odometry = WheelOdometry(
        wheel_radius=0.1,
        wheel_base=0.5
    )

    for _ in range(10):
        position = odometry.update(
            left_wheel_velocity=5.0,
            right_wheel_velocity=5.0,
            dt=0.1
        )

    print("===== WHEEL ODOMETRY =====")
    print(f"X position: {position[0]:.3f} m")
    print(f"Y position: {position[1]:.3f} m")
    print(f"Orientation: {math.degrees(position[2]):.2f} degrees")
