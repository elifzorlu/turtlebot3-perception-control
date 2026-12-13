% imu_response.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '34');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

imuSub = ros2subscriber(node, "/imu", "sensor_msgs/Imu", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);
imuMsg = receive(imuSub, 10); %#ok<NASGU>

velPub = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist", ...
    "Reliability", "reliable", "Durability", "volatile", "Depth", 10);
velMsg = ros2message(velPub);
pause(1);

holdTime = 10;
T = [];
arraygz = [];
arrayax = [];
arrayaz = [];
t0 = tic;

% Stationary baseline
velMsg.linear.x = 0.00;
velMsg.angular.z = 0.00;
send(velPub, velMsg);

while toc(t0) < holdTime
    imuMsg = receive(imuSub, 10);
    gz = imuMsg.angular_velocity.z;
    ax = imuMsg.linear_acceleration.x;
    az = imuMsg.linear_acceleration.z;
    T = [T; toc(t0)]; %#ok<AGROW>
    arraygz = [arraygz; gz]; %#ok<AGROW>
    arrayax = [arrayax; ax]; %#ok<AGROW>
    arrayaz = [arrayaz; az]; %#ok<AGROW>
    pause(0.05);
end

% Counterclockwise yaw pulse
velMsg.linear.x = 0.00;
velMsg.angular.z = 0.05;
send(velPub, velMsg);

while toc(t0) < 2 + holdTime
    imuMsg = receive(imuSub, 10);
    gz = imuMsg.angular_velocity.z;
    ax = imuMsg.linear_acceleration.x;
    az = imuMsg.linear_acceleration.z;
    T = [T; toc(t0)]; %#ok<AGROW>
    arraygz = [arraygz; gz]; %#ok<AGROW>
    arrayax = [arrayax; ax]; %#ok<AGROW>
    arrayaz = [arrayaz; az]; %#ok<AGROW>
    pause(0.05);
end

% Clockwise yaw pulse
velMsg.linear.x = 0.00;
velMsg.angular.z = -0.05;
send(velPub, velMsg);

while toc(t0) < 4 + holdTime
    imuMsg = receive(imuSub, 10);
    gz = imuMsg.angular_velocity.z;
    ax = imuMsg.linear_acceleration.x;
    az = imuMsg.linear_acceleration.z;
    T = [T; toc(t0)]; %#ok<AGROW>
    arraygz = [arraygz; gz]; %#ok<AGROW>
    arrayax = [arrayax; ax]; %#ok<AGROW>
    arrayaz = [arrayaz; az]; %#ok<AGROW>
    pause(0.05);
end

velMsg.linear.x = 0.00;
velMsg.angular.z = 0.00;
send(velPub, velMsg);

figure; plot(T, arraygz); grid on; xlabel('Time [s]'); ylabel('g_z [rad/s]'); title('gz');
figure; plot(T, arrayax); grid on; xlabel('Time [s]'); ylabel('a_x [m/s^2]'); title('ax');
figure; plot(T, arrayaz); grid on; xlabel('Time [s]'); ylabel('a_z [m/s^2]'); title('az');
