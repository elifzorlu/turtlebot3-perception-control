% sensor_visualizer.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '34');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

lidarSub = ros2subscriber(node, "/scan", "sensor_msgs/LaserScan", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);

scanMsg = receive(lidarSub, 10);
ranges = double(scanMsg.ranges(:));
N = numel(ranges);
angles = double(scanMsg.angle_min) + (0:N-1)' * double(scanMsg.angle_increment);

valid = ranges > scanMsg.range_min & ranges < scanMsg.range_max & ~isinf(ranges);

figure;
polarplot(angles(valid), ranges(valid), '.');
rlim([0 1]);
title("2D LiDAR Polar Scan (Within 1 m)");

camSub = ros2subscriber(node, "/image_raw/compressed", "sensor_msgs/CompressedImage", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 1);

imgMsg = receive(camSub, 10);
img = rosReadImage(imgMsg);

figure;
imshow(img);
title("RGB Camera Frame");
