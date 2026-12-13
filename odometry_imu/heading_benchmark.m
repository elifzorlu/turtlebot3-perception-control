% heading_benchmark.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '37');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

R = 0.033;
L = 0.287;

encSub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 50);
imuSub = ros2subscriber(node, "/imu", "sensor_msgs/Imu", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 50);
velPub = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist", ...
    "Reliability", "reliable", "Durability", "volatile", "Depth", 50);
velMsg = ros2message(velPub);

encMsg = receive(encSub, 10);
names = string(encMsg.name);
iL = find(names == "wheel_left_joint" | names == "left_wheel", 1);
iR = find(names == "wheel_right_joint" | names == "right_wheel", 1);

phiL_prev = encMsg.position(iL);
phiR_prev = encMsg.position(iR);

theta_enc = 0;
theta_enc_log = [];
yaw_imu_log = [];
t_log = [];

w_cmd = 1.0;
n_turns = 5;
runDuration = (2 * n_turns * pi) / w_cmd;
period = 0.01;

disp("Starting multi-turn yaw benchmark...");
velMsg.linear.x = 0.0;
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
    dtheta = (Dr - Dl) / L;
    theta_enc = theta_enc + dtheta;

    imuMsg = receive(imuSub, 1);
    q = imuMsg.orientation;
    eulZYX = quat2eul([q.w, q.x, q.y, q.z]);
    yaw_imu = eulZYX(1);

    theta_enc_log = [theta_enc_log; theta_enc]; %#ok<AGROW>
    yaw_imu_log = [yaw_imu_log; yaw_imu]; %#ok<AGROW>
    t_log = [t_log; toc(t0)]; %#ok<AGROW>
    pause(period);
end

velMsg.linear.x = 0.0;
velMsg.angular.z = 0.0;
send(velPub, velMsg);

theta_imu_log = unwrap(yaw_imu_log);
theta_imu_log = theta_imu_log - theta_imu_log(1);

figure('Name', 'Heading Comparison: Encoders vs IMU');
plot(t_log, theta_enc_log, 'b', 'LineWidth', 1.5); hold on;
plot(t_log, theta_imu_log, 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]'); ylabel('Heading Angle \theta [rad]');
legend('\theta_{enc} (Wheel Encoders)', '\theta_{IMU} (IMU Yaw)', 'Location', 'northwest');
title('Heading Angle Comparison for 5 Full Rotations');

final_diff = abs(theta_enc_log(end) - theta_imu_log(end));
fprintf('Final Angle Difference after 5 turns: %.4f rad (%.2f deg)\n', final_diff, rad2deg(final_diff));
