% object_following.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '47');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

lidarSub = ros2subscriber(node, "/scan", "sensor_msgs/LaserScan", ...
    "Reliability", "besteffort", "Durability", "volatile", "Depth", 10);
velPub = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist", ...
    "Reliability", "reliable", "Durability", "volatile", "Depth", 10);
velMsg = ros2message(velPub);

rho_ref = 0.4;
alpha_w = pi / 4;
rho_w = 1.0;
r = 0.3;
k_rho = 1.2;
k_alpha = 1.5;
v_max = 0.15;
omega_max = 1.0;

runDuration = 60;
t0 = tic;

timeLog = [];
rhoLog = [];
alphaLog = [];
vLog = [];
omegaLog = [];

wrap = @(a) atan2(sin(a), cos(a));

while toc(t0) < runDuration
    loopTimer = tic;

    scanMsg = receive(lidarSub, 1);
    ranges = double(scanMsg.ranges(:));
    N = numel(ranges);
    angles = double(scanMsg.angle_min) + (0:N-1)' * double(scanMsg.angle_increment);
    angles = wrap(angles);

    valid_range_idx = ranges > scanMsg.range_min & ranges < scanMsg.range_max & ~isinf(ranges);
    roi_idx = valid_range_idx & (abs(angles) <= alpha_w) & (ranges <= rho_w);

    if sum(roi_idx) == 0
        v = 0.0;
        omega = 0.0;
        rho = NaN;
        alpha = NaN;
    else
        roi_ranges = ranges(roi_idx);
        roi_angles = angles(roi_idx);
        x_R_roi = roi_ranges .* cos(roi_angles);
        y_R_roi = roi_ranges .* sin(roi_angles);

        [~, k] = min(roi_ranges);
        x_R_k = x_R_roi(k);
        y_R_k = y_R_roi(k);

        distances = hypot(x_R_roi - x_R_k, y_R_roi - y_R_k);
        object_points_idx = distances <= r;

        if sum(object_points_idx) == 0
            v = 0.0;
            omega = 0.0;
            rho = NaN;
            alpha = NaN;
        else
            x_c = mean(x_R_roi(object_points_idx));
            y_c = mean(y_R_roi(object_points_idx));

            rho = sqrt(x_c^2 + y_c^2);
            alpha = atan2(y_c, x_c);

            v = k_rho * (rho - rho_ref);
            omega = k_alpha * alpha;
        end
    end

    v = max(min(v, v_max), -v_max);
    omega = max(min(omega, omega_max), -omega_max);

    velMsg.linear.x = double(v);
    velMsg.angular.z = double(omega);
    send(velPub, velMsg);

    timeLog(end+1) = toc(t0); %#ok<AGROW>
    rhoLog(end+1) = rho; %#ok<AGROW>
    alphaLog(end+1) = alpha; %#ok<AGROW>
    vLog(end+1) = v; %#ok<AGROW>
    omegaLog(end+1) = omega; %#ok<AGROW>

    pause(max(0, 0.2 - toc(loopTimer)));
end

velMsg.linear.x = 0.0;
velMsg.angular.z = 0.0;
send(velPub, velMsg);
disp('Object following finished and robot stopped.');

figure;
subplot(2, 2, 1);
plot(timeLog, rhoLog, 'LineWidth', 1.5); hold on;
yline(rho_ref, '--r', '\rho_{ref}');
xlabel('Time [s]'); ylabel('\rho [m]'); title('Range vs Time'); grid on;

subplot(2, 2, 2);
plot(timeLog, alphaLog, 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('\alpha [rad]'); title('Bearing vs Time'); grid on;

subplot(2, 2, 3);
plot(timeLog, vLog, 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('v [m/s]'); title('Linear Velocity vs Time'); grid on;

subplot(2, 2, 4);
plot(timeLog, omegaLog, 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('\omega [rad/s]'); title('Angular Velocity vs Time'); grid on;
