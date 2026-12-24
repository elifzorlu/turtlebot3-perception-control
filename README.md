# TurtleBot3 Perception & Control

MATLAB and ROS 2 modules for mobile robot sensor bringup, discrete odometry, IMU heading evaluation, polar motion control, 2D LiDAR mapping/following, and ArUco landmark localization on a differential-drive TurtleBot3 platform.

*ME 425 Mobile Robotics course team project.*

## Demos

| Robot train (1.75×) | ArUco landmark mapping (~10×) |
|---|---|
| <img src="media/turtlebot-following.gif" width="360"> | <img src="media/aruco-mapping.gif" width="420"> |
| One TurtleBot3 follows another using LiDAR range/bearing control | Teleoperated run, wheel odometry + ArUco detections |

| Time-to-collision stop (1.5×) | Camera-based lane keeping (1.5×) |
|---|---|
| <img src="media/turtlebot-visual-approach.gif" width="420"> | <img src="media/turtlebot-lane-following.gif" width="300"> |
| Stops before the target (v = 0.15 m/s, n = 10) | Best run: v = 0.10 m/s, kα = 1 |

*Code for the time-to-collision and lane keeping demos is not included in this repository.*

<img src="media/aruco-map-final.png" width="700">

## Measured Results

- **Camera calibration:** 0.70 px mean reprojection error over 18 images.
- **ArUco ranging (0.5–1.5 m):** forward bias under 1 cm; lateral bias up to 3.2 cm at 1.5 m.
- **Following:** settled at 0.40–0.42 m once the target stopped (0.40 m setpoint).

## Repository Structure

- **`sensor_bringup/`**
  - `sensor_visualizer.m`: Subscribes to `/scan` and `/image_raw/compressed` to visualize 2D LiDAR polar ranges and RGB camera frames.
  - `open_loop_kinematics.m`: Publishes `/cmd_vel` velocity segments (forward, reverse, in-place rotation) and logs `/joint_states` wheel angles.
  - `imu_response.m`: Subscribes to `/imu` to log yaw rate (`angular_velocity.z`) and linear accelerations (`ax`, `az`) during stationary and yaw-pulse motions.
- **`odometry_imu/`**
  - `linear_odometry.m`: Computes discrete differential-drive pose `(x, y, θ)` during forward/reverse straight-line motion and compares against the desired trajectory.
  - `circular_odometry.m`: Evaluates discrete odometry pose integration along circular trajectories across velocity and sampling-period settings.
  - `heading_benchmark.m`: Benchmarks encoder-integrated heading against unwrapped `/imu` yaw over multi-turn in-place rotations.
- **`polar_motion_control/`**
  - `polar_controller.m`: Implements polar-coordinate feedback control `(ρ, α, β)` with reverse-motion handling (`|α| > π/2`) across fixed-goal parking and moving-goal (linear and circular) modes.
- **`lidar_mapping_tracking/`**
  - `lidar_scan.m`: Filters invalid LiDAR beams and projects valid scans from polar to Cartesian coordinates in the robot frame.
  - `live_lidar_map.m`: Transforms filtered LiDAR scans into the inertial frame using encoder odometry to build a live 2D map.
  - `object_following.m`: Extracts a front-facing ROI, clusters object points around the nearest scan point, and applies proportional range/bearing control on `/cmd_vel`.
- **`aruco_landmarks/`**
  - `capture_calib.m`: Captures calibration frames from `/image_raw/compressed` for camera intrinsic calibration.
  - `aruco_detector.m`: Detects ArUco markers, transforms marker translations into the robot frame, computes pixel-edge depth estimates, and logs summary statistics.
  - `landmark_mapper.m`: Combines `/joint_states` odometry with ArUco detections within a range threshold to map per-ID landmarks in the inertial frame.

## ROS 2 Interfaces

- **Subscribed:** `/scan` (`sensor_msgs/LaserScan`), `/image_raw/compressed` (`sensor_msgs/CompressedImage`), `/joint_states` (`sensor_msgs/JointState`), `/imu` (`sensor_msgs/Imu`)
- **Published:** `/cmd_vel` (`geometry_msgs/Twist`)

## Key Takeaways

- **Wheel Odometry vs. IMU:** Encoder odometry tracks straight-line motion cleanly, while turning maneuvers introduce wheel slip/scrubbing and heading drift that accumulate over time compared to IMU yaw.
- **Proportional Control Behavior:** Proportional distance control settles with a steady-state lag (`ρ_ss = v_G / k_ρ`) when tracking a moving target at constant speed and is bounded by velocity saturation limits.
- **Perception Edge Cases:** Reflective/transparent surfaces and rapid target motion outside the field of view can cause sparse returns, dropouts, or cluster switching without temporal gating.
