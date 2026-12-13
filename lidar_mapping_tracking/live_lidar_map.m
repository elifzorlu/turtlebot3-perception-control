% live_lidar_map.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '47');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

lidarSub = ros2subscriber(node, "/scan", "sensor_msgs/LaserScan", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);
encSub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);

x = 0; y = 0; theta = 0;
R = 0.033;
L = 0.287;

encMsg = receive(encSub, 10);
names = string(encMsg.name);
iL = find(names == "wheel_left_joint" | names == "left_wheel", 1);
iR = find(names == "wheel_right_joint" | names == "right_wheel", 1);
phiL_prev = encMsg.position(iL);
phiR_prev = encMsg.position(iR);

runDuration = 60;
t0 = tic;

figure;
hMap = plot(NaN, NaN, 'k.');
grid on; axis equal;
xlabel('X_I [m]'); ylabel('Y_I [m]');
title('Live Map in Inertial Frame');
hold on;

while toc(t0) < runDuration
    scanMsg = receive(lidarSub, 1);
    ranges = double(scanMsg.ranges(:));
    N = numel(ranges);
    angles = double(scanMsg.angle_min) + (0:N-1)' * double(scanMsg.angle_increment);

    valid = ranges > scanMsg.range_min & ranges < scanMsg.range_max & ~isinf(ranges);
    if sum(valid) == 0
        continue;
    end

    x_R = ranges(valid) .* cos(angles(valid));
    y_R = ranges(valid) .* sin(angles(valid));

    encMsg = receive(encSub, 1);
    phiL_curr = encMsg.position(iL);
    phiR_curr = encMsg.position(iR);

    dphiL = phiL_curr - phiL_prev;
    dphiR = phiR_curr - phiR_prev;
    phiL_prev = phiL_curr;
    phiR_prev = phiR_curr;

    dsL = R * dphiL;
    dsR = R * dphiR;
    ds = (dsR + dsL) / 2;
    dtheta = (dsR - dsL) / L;

    theta_mid = theta + dtheta / 2;
    x = x + ds * cos(theta_mid);
    y = y + ds * sin(theta_mid);
    theta = theta + dtheta;

    rotMatrix = [cos(theta), -sin(theta); sin(theta), cos(theta)];
    points_R = [x_R'; y_R'];
    points_I = [x; y] + rotMatrix * points_R;

    oldX = get(hMap, 'XData');
    oldY = get(hMap, 'YData');
    set(hMap, 'XData', [oldX, points_I(1, :)], 'YData', [oldY, points_I(2, :)]);
    drawnow;
end

disp('Live map generation finished.');
