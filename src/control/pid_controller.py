class PIDController:
    def __init__(self, kp, ki, kd, output_limits=(-100, 100)):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.output_min, self.output_max = output_limits

        self.integral = 0.0
        self.previous_error = 0.0
        self.first_run = True

    def compute(self, setpoint, measured_value, dt):
        if dt <= 0:
            raise ValueError("dt must be greater than zero.")

        error = setpoint - measured_value

        proportional = self.kp * error

        self.integral += error * dt
        integral = self.ki * self.integral

        if self.first_run:
            derivative = 0.0
            self.first_run = False
        else:
            derivative = self.kd * (
                error - self.previous_error
            ) / dt

        output = proportional + integral + derivative

        output = max(
            self.output_min,
            min(self.output_max, output)
        )

        self.previous_error = error

        return output
        