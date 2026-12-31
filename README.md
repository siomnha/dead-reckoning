# UAV Dead Reckoning and LiDAR–Inertial Odometry

A MATLAB simulation of 3D UAV state estimation that compares IMU-only dead reckoning with LiDAR–inertial fusion using a 9-state error-state Extended Kalman Filter (EKF).

![3D reference, IMU-only and LiDAR–inertial EKF trajectories](assets/trajectory-comparison.webp)

## Overview

- **Trajectory generation** — cubic Hermite interpolation of timestamped waypoints in a local East–North–Up (ENU) frame.
- **Inertial navigation** — sample-by-sample attitude, velocity and position propagation from simulated gyroscope and accelerometer measurements with configurable bias and noise.
- **LiDAR–inertial fusion** — EKF correction of position, velocity and attitude using residuals from observations of known 3D landmarks.
- **Evaluation** — comparison against the reference trajectory, including position error over time, final error and animated 3D playback.

## Simulation Results

| Parameter | Default |
| --- | ---: |
| Trajectory duration | 245 s |
| Timed waypoints | 6 |
| IMU update interval | 1 s |
| LiDAR observation range | 180 m |
| Random seed | 7 |

![3D position error over time for IMU-only dead reckoning and LiDAR–inertial EKF](assets/position-error.webp)

In the illustrated simulation, IMU-only position error grows to approximately **108 m** by the end of the trajectory. The LiDAR–inertial EKF error remains close to zero at the scale of the plot, demonstrating the effect of landmark-based corrections on accumulated inertial drift.

These are illustrative simulation results using synthetic observations and known landmark correspondences. They do not establish real-world positioning accuracy or validate a full LiDAR mapping and odometry system.

## Run

Clone the repository and open it in MATLAB:

```bash
git clone https://github.com/siomnha/dead-reckoning.git
cd dead-reckoning
```

Run the self-contained script:

```matlab
dead_reckoning
```

The script generates an animated 3D trajectory, static trajectory and error plots, a geographic map, and simulated IMU measurements. It does not require MATLAB's `dreckon` function.

Edit the waypoint matrix, `sampleTime`, `imuParams`, and `lioParams` at the top of [`dead_reckoning.m`](dead_reckoning.m) to explore different scenarios. The default model uses gravity-compensated acceleration and a local spherical-Earth approximation for short routes.
