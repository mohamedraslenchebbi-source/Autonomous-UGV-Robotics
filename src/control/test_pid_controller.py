import matplotlib.pyplot as plt
from pid_controller import PIDController

# PID configuration
pid = PIDController(
    kp=2.0,
    ki=0.5,
    kd=0.1,
    output_limits=(-100, 100)
)

# Simulation parameters
setpoint = 100.0
measured_speed = 0.0
dt = 0.1
simulation_time = 10.0

time_values = []
speed_values = []
control_values = []

# Simulate motor response
for step in range(int(simulation_time / dt)):
    current_time = step * dt

    control = pid.compute(
        setpoint,
        measured_speed,
        dt
    )

    # Simplified motor model
    measured_speed += (control - measured_speed) * 0.15

    time_values.append(current_time)
    speed_values.append(measured_speed)
    control_values.append(control)

# Plot results
plt.figure(figsize=(10, 6))

plt.plot(
    time_values,
    speed_values,
    label="Measured Motor Speed"
)

plt.axhline(
    y=setpoint,
    linestyle="--",
    label="Target Speed"
)

plt.xlabel("Time (s)")
plt.ylabel("Motor Speed")
plt.title("PID Motor Speed Control Simulation")
plt.grid(True)
plt.legend()

plt.tight_layout()
plt.savefig("results/pid_motor_speed_simulation.png", dpi=300)
plt.show()

print(f"Target speed: {setpoint:.2f}")
print(f"Final motor speed: {measured_speed:.2f}")
print("PID simulation completed.")