# Autonomous UGV – Intelligent Mobile Robotics




\


## Overview

Autonomous UGV is a robotics engineering project focused on the development of an intelligent Unmanned Ground Vehicle capable of autonomous navigation, obstacle detection and avoidance, and multi-sensor integration.

The project aims to develop a modular robotic architecture combining LiDAR, GPS, and IMU sensors to achieve reliable localization, environmental perception, and autonomous mobility.

Development will initially focus on software architecture and simulation, followed by potential hardware implementation.

## Project Objectives

- Develop an autonomous mobile robot architecture.
- Implement LiDAR-based obstacle detection and avoidance.
- Integrate GPS and IMU sensors for localization.
- Explore sensor fusion techniques using an Extended Kalman Filter (EKF).
- Implement autonomous waypoint navigation.
- Develop path planning and motion control algorithms.
- Evaluate the system through simulation and testing.

## System Architecture

The proposed architecture consists of five main modules:

1. **Perception:** Environmental sensing using LiDAR.
2. **Localization:** Position and orientation estimation using GPS, IMU, and odometry.
3. **Sensor Fusion:** Combining measurements using filtering techniques.
4. **Navigation:** Waypoint following and path planning.
5. **Motion Control:** Motor control and obstacle avoidance.

## Proposed Technologies

| Category            | Technologies           |
| ------------------- | ---------------------- |
| Programming         | Python, C++            |
| Robotics Middleware | ROS 2                  |
| Simulation          | Gazebo                 |
| Visualization       | RViz2                  |
| Perception          | LiDAR                  |
| Localization        | GPS, IMU               |
| Sensor Fusion       | Extended Kalman Filter |
| Version Control     | Git, GitHub            |

## Repository Structure

```text
Autonomous-UGV-Robotics/
│
├── docs/
│   ├── architecture/
│   └── images/
│
├── src/
│   ├── sensors/
│   ├── localization/
│   ├── navigation/
│   ├── obstacle_avoidance/
│   └── control/
│
├── simulation/
│   ├── worlds/
│   ├── models/
│   └── launch/
│
├── config/
├── tests/
├── results/
│
├── requirements.txt
├── .gitignore
└── README.md
```

## Obstacle Avoidance Simulation

A geometric path-planning simulation was developed to demonstrate autonomous obstacle avoidance for the differential-drive UGV.

The simulation includes:

- Robot starting position and target destination.
- Circular obstacle detection environment.
- Safety zone around the obstacle.
- Tangent-based geometric path planning.
- Entry and exit tangent points.
- Trajectory visualization using Matplotlib.

The robot follows a planned path around the safety zone to reach its target.

![Obstacle Avoidance Simulation](results/obstacle_avoidance_simulation.png)

## PID Motor Speed Controller

A PID-based motor speed controller was implemented to regulate the speed of the UGV's motors.

The controller includes:

- Proportional (P) control.
- Integral (I) control.
- Derivative (D) control.
- Configurable PID gains (Kp, Ki, Kd).
- Output limits.
- Motor speed response simulation.

A simplified motor model was used to evaluate the controller's ability to reach a target speed.

![PID Motor Speed Control Simulation](results/pid_motor_speed_simulation.png)

## Sensor Fusion – GPS and Kalman Filter

A simplified sensor fusion module was developed to improve UGV position estimation using a Kalman Filter.

The simulation includes:

- GPS position measurements with simulated noise.
- Motion prediction using a constant-velocity model.
- Kalman Filter prediction and correction steps.
- Position estimation and noise reduction.
- Comparison between true, GPS-measured, and estimated positions.

The simulation demonstrates how sensor fusion can improve position estimation for autonomous mobile robots.

![Sensor Fusion Simulation](results/sensor_fusion_simulation.png)


## A* Autonomous Path Planning

An A* path planning algorithm was implemented for autonomous UGV navigation.

The module includes:

- 2D occupancy grid representation.
- Euclidean distance heuristic.
- 8-directional movement.
- Diagonal obstacle-corner collision prevention.
- Optimal path search using movement costs.
- Path visualization with Matplotlib.
- Unit tests covering pathfinding and obstacle avoidance.

The simulation demonstrates how an autonomous mobile robot can find a collision-free path between a starting position and a target.

### Simulation Result

![A* Path Planning](results/a_star_path_planning.png)

### Unit Tests

Three unit tests successfully validate:

- Path existence.
- Obstacle avoidance.
- No-path detection.


## Development Roadmap

- [ ] Define the robotic system architecture.
- [ ] Set up the development environment.
- [ ] Create the robot model and simulation environment.
- [ ] Implement sensor integration.
- [ ] Develop LiDAR-based obstacle detection.
- [ ] Implement localization and sensor fusion.
- [ ] Develop autonomous waypoint navigation.
- [ ] Implement path planning and motion control.
- [ ] Perform simulation and performance evaluation.
- [ ] Document results and prepare hardware implementation.

## Project Status

**Current Phase:** Initial project setup and architecture design.

This project is under active development. Implementation, simulation results, and performance evaluations will be documented as development progresses.



## Dijkstra vs A* Algorithm Comparison

A comparative evaluation of Dijkstra's algorithm and A* was performed using a 20x20 occupancy grid with static obstacles.

The experiment compares:

- Optimal path cost.
- Number of explored nodes.
- Average execution time over 100 runs.
- Execution time standard deviation.

### Experimental Results

| Metric | Dijkstra | A* |
|---|---:|---:|
| Path Cost | 25.9 | 25.9 |
| Explored Nodes | 366 | 150 |
| Average Execution Time | 0.6147 ms | 0.2948 ms |
| Standard Deviation | 0.0070 ms | 0.0098 ms |

A* explored approximately 59% fewer nodes than Dijkstra while finding a path with the same cost.

### Path Planning Comparison

![Dijkstra vs A*](results/dijkstra_vs_astar.png)

### Performance Comparison

![Algorithm Performance](results/algorithm_performance_comparison.png)



## Wheel Odometry – UGV Localization

A differential-drive wheel odometry module was developed to estimate the UGV's position and orientation from wheel angular velocities.

### Features

- Differential-drive kinematic model.
- Left and right wheel velocity calculations.
- Linear and angular velocity estimation.
- Position and orientation tracking.
- Trajectory simulation with straight motion and turning phases.
- Unit testing for different motion scenarios.

### Simulation Results

The simulation illustrates the estimated UGV trajectory during straight-line motion, left turns, and right turns.

![Wheel Odometry Simulation](results/wheel_odometry_simulation.png)

## Wheel Odometry, IMU and Sensor Fusion

A localization module was developed to estimate the UGV's position and orientation using wheel odometry and simulated IMU measurements.

### Features

- Differential-drive wheel odometry.
- Simulated gyroscope measurements with noise and bias.
- Complementary filter for odometry and IMU fusion.
- Orientation estimation and drift reduction.
- Trajectory and orientation comparison.
- Unit testing for localization components.

### Experimental Results

The simulation compares the true orientation, wheel odometry, IMU gyroscope, and fused orientation.

| Estimation | Final Orientation |
|---|---:|
| True Orientation | 22.92° |
| Wheel Odometry | 22.92° |
| IMU Gyroscope | 33.68° |
| Odometry + IMU Fusion | 25.75° |

The complementary filter reduced the IMU orientation error by approximately 73.7% in this simulation.

### Simulation

![Odometry and IMU Fusion](results/odometry_imu_fusion.png)

### Unit Testing

All 11 localization unit tests passed successfully.


## Occupancy Grid Mapping and LiDAR Simulation

A simulated 2D LiDAR-based mapping system was developed for the Autonomous UGV project.

### Features

- 2D Occupancy Grid representation.
- Simulated 360-degree LiDAR sensor.
- Obstacle detection using ray casting.
- Robot trajectory simulation.
- Multi-scan LiDAR integration.
- Progressive occupancy map construction.
- Visualization of the ground-truth environment and estimated map.

### Simulation Results

| Metric | Result |
|---|---:|
| LiDAR scans | 10 |
| Total LiDAR rays | 3,600 |
| Detected occupied cells | 18 |
| Explored free cells | 755 |
| Unit tests passed | 13/13 |

### Visualization

![LiDAR Multi-Scan Mapping](results/multi_scan_mapping.png)

The simulation demonstrates how multiple LiDAR scans collected from different robot positions can be integrated into a shared occupancy grid.

Note: This is a simulated mapping system. It does not yet implement full SLAM or real-world LiDAR integration.


## Monte Carlo Localization (MCL)

A particle filter-based localization system was developed to estimate the pose of the Autonomous UGV in a simulated environment.

### Features

- Particle initialization around an estimated robot pose.
- Motion prediction with Gaussian noise.
- Measurement-based particle weighting.
- Particle resampling.
- Robot pose estimation (X, Y, Theta).
- Localization error evaluation using RMSE.
- Estimated trajectory and orientation visualization.

### Particle Filter Architecture

The localization system implements five main operations:

1. **Initialization:** Generates particles around an initial pose.
2. **Prediction:** Updates particle positions using the robot motion model.
3. **Weight Update:** Assigns particle weights according to simulated position measurements.
4. **Resampling:** Selects particles according to their normalized weights.
5. **Pose Estimation:** Computes the estimated robot position and orientation.

### Simulation Results

| Metric | Result |
|---|---:|
| Number of particles | 500 |
| Position RMSE | 0.0857 m |
| Mean localization error | 0.0747 m |
| Final localization error | 0.0585 m |
| Estimated orientation | 57.40° |
| Unit tests passed | 12/12 |

### Visualization

![Monte Carlo Localization Simulation](results/mcl_simulation.png)

The simulation demonstrates particle-based robot localization and trajectory estimation under noisy motion and simulated position measurements.

**Note:** This is an initial MCL simulation using synthetic X/Y position measurements. LiDAR-based localization against a known occupancy map is planned as a future development.


## LiDAR-Based Monte Carlo Localization

An enhanced particle filter-based localization system integrating simulated LiDAR measurements with a known occupancy grid map.

### Features

- Simulated 2D LiDAR sensor.
- Ray-casting-based measurement prediction.
- Particle-based robot localization.
- LiDAR measurement likelihood evaluation.
- Particle weighting and resampling.
- Robot trajectory estimation.
- Localization accuracy evaluation using RMSE.

### Simulation Results

| Metric | Result |
|---|---:|
| Number of particles | 500 |
| LiDAR rays | 36 |
| Position RMSE | 0.3855 m |
| Mean localization error | 0.3067 m |
| Final localization error | 0.1292 m |
| MCL and LiDAR unit tests | 17/17 |

### Visualization

![LiDAR-Based Monte Carlo Localization](results/lidar_mcl_simulation.png)

The simulation demonstrates how LiDAR measurements and particle filtering can be combined to estimate the position of a mobile robot in a known environment.

**Note:** This is a simulated localization prototype using a known occupancy grid and synthetic LiDAR measurements. It is not a complete SLAM system or a real-world hardware validation.
## Author

**Mohamed Raslen Chebbi**

Mechatronics & R&D Engineer | Robotics | AI & Intelligent Systems

GitHub: [mohamedraslenchebbi-source](https://github.com/mohamedraslenchebbi-source)

