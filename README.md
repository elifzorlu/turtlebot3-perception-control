# TurtleBot3 Perception & Control

MATLAB and ROS 2 modules for mobile robot sensor bringup, discrete odometry, IMU heading evaluation, polar motion control, 2D LiDAR mapping/following, and ArUco landmark localization on a differential-drive TurtleBot3 platform.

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
