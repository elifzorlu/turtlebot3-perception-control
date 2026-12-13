% lidar_scan.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '47');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');
lidarSub = ros2subscriber(node, "/scan", "sensor_msgs/LaserScan", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);

scanMsg = receive(lidarSub, 10);
ranges = double(scanMsg.ranges(:));
N = numel(ranges);
angles = double(scanMsg.angle_min) + (0:N-1)' * double(scanMsg.angle_increment);

valid = ranges > scanMsg.range_min & ranges < 1 & ~isinf(ranges);

x_R = ranges(valid) .* cos(angles(valid));
y_R = ranges(valid) .* sin(angles(valid));

figure;
plot(x_R, y_R, '.');
grid on; axis equal;
xlabel('X_R [m]'); ylabel('Y_R [m]');
title('Single LiDAR Scan in Robot Frame');
