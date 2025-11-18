# MRDVS_fusion

ROS2 Foxy package for 3-DOF pose estimation using loosely coupled Extended Kalman Filter (EKF).

## Overview

This package implements a loosely coupled EKF that fuses:
- **Odometry** (nav_msgs/Odometry) for propagation
- **Pose measurements** (geometry_msgs/PoseStamped) for measurement updates

The filter estimates a 3-DOF pose: `(x, y, theta)`

## Architecture

### Components

1. **EKF3DOF Class** ([ekf_3dof.hpp](include/MRDVS_fusion/ekf_3dof.hpp), [ekf_3dof.cpp](src/ekf_3dof.cpp))
   - Core EKF implementation
   - Prediction step using velocity commands
   - Update step using pose measurements

2. **EKFFusionNode** ([ekf_fusion_node.cpp](src/ekf_fusion_node.cpp))
   - ROS2 node that integrates the EKF
   - Subscribes to odometry and pose topics
   - Publishes fused pose with covariance

### Topics

**Subscribed:**
- `/odom` (nav_msgs/Odometry) - Odometry for propagation
- `/pose` (geometry_msgs/PoseStamped) - Pose measurements for updates

**Published:**
- `/ekf_pose` (geometry_msgs/PoseWithCovarianceStamped) - Fused pose estimate

## Building

```bash
cd /home/jay/catkin_1014
colcon build --packages-select MRDVS_fusion
source install/setup.bash
```

## Usage

### Launch with default parameters

```bash
ros2 launch MRDVS_fusion ekf_fusion.launch.py
```

### Launch with custom parameters

```bash
ros2 run MRDVS_fusion ekf_fusion_node --ros-args --params-file /path/to/your/params.yaml
```

### Configuration

Edit [config/ekf_params.yaml](config/ekf_params.yaml) to customize:

- **Topic names**: Change input/output topics
- **Process noise**: Tune propagation uncertainty (lower = trust odometry more)
- **Measurement noise**: Tune measurement uncertainty (lower = trust pose measurements more)
- **Publish rate**: Output frequency in Hz

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `odom_topic` | string | "/odom" | Odometry topic name |
| `pose_topic` | string | "/pose" | Pose measurement topic name |
| `output_topic` | string | "/ekf_pose" | Output topic name |
| `process_noise_x` | double | 0.01 | Process noise for x position |
| `process_noise_y` | double | 0.01 | Process noise for y position |
| `process_noise_theta` | double | 0.01 | Process noise for orientation |
| `measurement_noise_x` | double | 0.1 | Measurement noise for x position |
| `measurement_noise_y` | double | 0.1 | Measurement noise for y position |
| `measurement_noise_theta` | double | 0.1 | Measurement noise for orientation |
| `publish_rate` | double | 50.0 | Publishing frequency (Hz) |

## How it Works

### Prediction (Propagation)
When odometry is received:
1. Extract linear velocity `v` and angular velocity `w`
2. Compute time step `dt`
3. Propagate state using motion model:
   - `x_k+1 = x_k + v * cos(theta) * dt`
   - `y_k+1 = y_k + v * sin(theta) * dt`
   - `theta_k+1 = theta_k + w * dt`
4. Update covariance using Jacobian

### Update (Measurement)
When pose measurement is received:
1. Compute innovation (difference between measurement and prediction)
2. Calculate Kalman gain
3. Update state and covariance

## Tuning Guidelines

- **If output is too noisy**: Increase measurement noise parameters
- **If output lags behind measurements**: Decrease measurement noise parameters
- **If output drifts too much**: Increase process noise parameters
- **If output is too smooth and misses dynamics**: Decrease process noise parameters

## Dependencies

- ROS2 Foxy
- Eigen3
- rclcpp
- nav_msgs
- geometry_msgs
- tf2
- tf2_geometry_msgs
