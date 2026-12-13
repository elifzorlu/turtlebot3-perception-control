% circular_odometry.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '37');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

R = 0.033;
L = 0.287;

encSub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);
velPub = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist", ...
    "Reliability", "reliable", "Durability", "volatile", "Depth", 10);
velMsg = ros2message(velPub);

encMsg = receive(encSub, 10);
names = string(encMsg.name);
iL = find(names == "wheel_left_joint" | names == "left_wheel", 1);
iR = find(names == "wheel_right_joint" | names == "right_wheel", 1);

phiL_prev = encMsg.position(iL);
phiR_prev = encMsg.position(iR);

x = 0; y = 0; theta = 0;
x_log = 0; y_log = 0; theta_log = 0; t_log = 0; %#ok<NASGU>

v_cmd = 0.10;
w_cmd = 0.15;
runDuration = 12;
period = 0.02;

velMsg.linear.x = v_cmd;
velMsg.angular.z = w_cmd;
send(velPub, velMsg);

t0 = tic;
while toc(t0) < runDuration
    encMsg = receive(encSub, 1);
    phiL_curr = encMsg.position(iL);
    phiR_curr = encMsg.position(iR);

    dphi_L = phiL_curr - phiL_prev;
    dphi_R = phiR_curr - phiR_prev;
    phiL_prev = phiL_curr;
    phiR_prev = phiR_curr;

    Dl = R * dphi_L;
    Dr = R * dphi_R;
    Dc = (Dr + Dl) / 2;
    dtheta = (Dr - Dl) / L;

    x = x + Dc * cos(theta + dtheta / 2);
    y = y + Dc * sin(theta + dtheta / 2);
    theta = theta + dtheta;

    x_log = [x_log; x]; %#ok<AGROW>
    y_log = [y_log; y]; %#ok<AGROW>
    theta_log = [theta_log; theta]; %#ok<AGROW>
    t_log = [t_log; toc(t0)]; %#ok<AGROW>
    pause(period);
end

velMsg.linear.x = 0.0;
velMsg.angular.z = 0.0;
send(velPub, velMsg);

rc = v_cmd / w_cmd;
theta_des = w_cmd * t_log;
x_des = rc * sin(theta_des);
y_des = rc * (1 - cos(theta_des));

figure('Name', 'Circular Motion: Desired vs Calculated Odometry');
plot(x_des, y_des, 'k--', 'LineWidth', 2); hold on;
plot(x_log, y_log, 'r-', 'LineWidth', 1.5);
grid on; axis equal;
xlabel('X [m]'); ylabel('Y [m]');
legend('Desired Arc', 'Calculated Odometry', 'Location', 'best');
title(sprintf('Circular Motion (v=%.2f m/s, w=%.2f rad/s, Ts=%.2f s)', v_cmd, w_cmd, period));
