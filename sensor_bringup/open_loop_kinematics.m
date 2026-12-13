% open_loop_kinematics.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '34');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

encSub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);

encMsg = receive(encSub, 10);
names = string(encMsg.name);
iL = find(names == "wheel_left_joint" | names == "left_wheel", 1);
iR = find(names == "wheel_right_joint" | names == "right_wheel", 1);

phiL0 = encMsg.position(iL);
phiR0 = encMsg.position(iR);

velPub = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist", ...
    "Reliability", "reliable", "Durability", "volatile", "Depth", 10);
velMsg = ros2message(velPub);
pause(1);

segmentTime = 5;
T = [];
arrayL = [];
arrayR = [];
t0 = tic;

% Forward translation
velMsg.linear.x = 0.10;
velMsg.angular.z = 0.00;
send(velPub, velMsg);

while toc(t0) < segmentTime
    encMsg = receive(encSub, 1);
    phiL = encMsg.position(iL) - phiL0;
    phiR = encMsg.position(iR) - phiR0;
    arrayL = [arrayL; phiL]; %#ok<AGROW>
    arrayR = [arrayR; phiR]; %#ok<AGROW>
    T = [T; toc(t0)]; %#ok<AGROW>
    pause(0.05);
end

% Reverse translation
velMsg.linear.x = -0.10;
velMsg.angular.z = 0.00;
send(velPub, velMsg);

while toc(t0) < 2 * segmentTime
    encMsg = receive(encSub, 1);
    phiL = encMsg.position(iL) - phiL0;
    phiR = encMsg.position(iR) - phiR0;
    arrayL = [arrayL; phiL]; %#ok<AGROW>
    arrayR = [arrayR; phiR]; %#ok<AGROW>
    T = [T; toc(t0)]; %#ok<AGROW>
    pause(0.05);
end

% In-place rotation
velMsg.linear.x = 0.00;
velMsg.angular.z = 0.628;
send(velPub, velMsg);

while toc(t0) < 4 * segmentTime
    encMsg = receive(encSub, 1);
    phiL = encMsg.position(iL) - phiL0;
    phiR = encMsg.position(iR) - phiR0;
    arrayL = [arrayL; phiL]; %#ok<AGROW>
    arrayR = [arrayR; phiR]; %#ok<AGROW>
    T = [T; toc(t0)]; %#ok<AGROW>
    pause(0.05);
end

velMsg.linear.x = 0.00;
velMsg.angular.z = 0.00;
send(velPub, velMsg);

figure;
plot(T, arrayL);
grid on;
xlabel('Time [s]'); ylabel('Left Wheel Angle [rad]'); title('Left Wheel Encoder');

figure;
plot(T, arrayR);
grid on;
xlabel('Time [s]'); ylabel('Right Wheel Angle [rad]'); title('Right Wheel Encoder');
