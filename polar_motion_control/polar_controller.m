% polar_controller.m
clear; close all; clc;

try
    clear node;
catch
end

node = ros2node("/polar_motion_controller");
velPub = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist");
velMsg = ros2message(velPub);

encSub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState");
initMsg = receive(encSub, 10);

lIdx = find(strcmp(initMsg.name, 'wheel_left_joint'), 1);
rIdx = find(strcmp(initMsg.name, 'wheel_right_joint'), 1);

El_prev = initMsg.position(lIdx);
Er_prev = initMsg.position(rIdx);

R = 0.033;
L = 0.287;

% Mode 1: Fixed goal parking
% Mode 2: Linear moving goal
% Mode 3: Circular moving goal
mode = 2;

if mode == 1
    x = -0.5;
    y = -0.2;
    theta = 0.0;
    k_rho = 0.5;
    k_alpha = 0.75;
    k_beta = -0.2;
elseif mode == 2
    x = -0.05;
    y = 0.0;
    theta = 0.0;
    k_rho = 0.8;
    k_alpha = 0.0;
    k_beta = 0.0;
elseif mode == 3
    x = -0.05;
    y = 0.0;
    theta = 0.0;
    k_rho = 0.6;
    k_alpha = 1.2;
    k_beta = -0.25;
end

V_MAX = 0.15;
W_MAX = 1.00;

runDuration = 40;
t_log = [];
x_log = [];
y_log = [];
theta_log = [];
rho_log = [];
alpha_log = [];
beta_log = [];
v_log = [];
w_log = [];
xg_log = [];
yg_log = [];

t0 = tic;
disp("Starting control loop...");
loopRate = ros2rate(node, 20);

while toc(t0) < runDuration
    t = toc(t0);

    encMsg = encSub.LatestMessage;
    if isempty(encMsg)
        waitfor(loopRate);
        continue;
    end

    El_curr = encMsg.position(lIdx);
    Er_curr = encMsg.position(rIdx);

    dEl = El_curr - El_prev;
    dEr = Er_curr - Er_prev;
    El_prev = El_curr;
    Er_prev = Er_curr;

    Dr = R * dEr;
    Dl = R * dEl;
    Dc = (Dr + Dl) / 2.0;
    dTheta = (Dr - Dl) / L;

    x = x + Dc * cos(theta + dTheta / 2.0);
    y = y + Dc * sin(theta + dTheta / 2.0);
    theta = wrapToPi(theta + dTheta);

    if mode == 1
        x_G = 0.0;
        y_G = 0.0;
        th_G = 0.0;
    elseif mode == 2
        v_G = 0.10;
        x_G = v_G * t;
        y_G = 0.0;
        th_G = 0.0;
        if x_G >= 2.5
            break;
        end
    elseif mode == 3
        v_G = 0.08;
        Rc = 0.4;
        phi = (v_G * t) / Rc;
        x_G = Rc * sin(phi);
        y_G = Rc * (1.0 - cos(phi));
        th_G = phi;
        if phi >= 2 * pi + 0.35
            break;
        end
    end

    dx = x_G - x;
    dy = y_G - y;
    rho = sqrt(dx^2 + dy^2);
    alpha = wrapToPi(-theta + atan2(dy, dx));
    beta = wrapToPi(-theta - alpha + th_G);

    direction = 1.0;
    if abs(alpha) > pi / 2
        direction = -1.0;
        alpha = wrapToPi(alpha + pi);
        beta = wrapToPi(beta + pi);
    end

    if mode == 1 && rho < 0.02
        velMsg.linear.x = 0.0;
        velMsg.angular.z = 0.0;
        send(velPub, velMsg);
        disp("Goal reached within 0.02 m threshold.");
        break;
    end

    v = direction * (k_rho * rho);
    w = k_alpha * alpha + k_beta * beta;

    v = max(-V_MAX, min(V_MAX, v));
    w = max(-W_MAX, min(W_MAX, w));

    velMsg.linear.x = double(v);
    velMsg.angular.z = double(w);
    send(velPub, velMsg);

    t_log(end+1) = t; %#ok<AGROW>
    x_log(end+1) = x; %#ok<AGROW>
    y_log(end+1) = y; %#ok<AGROW>
    theta_log(end+1) = theta; %#ok<AGROW>
    rho_log(end+1) = rho; %#ok<AGROW>
    alpha_log(end+1) = alpha; %#ok<AGROW>
    beta_log(end+1) = beta; %#ok<AGROW>
    v_log(end+1) = v; %#ok<AGROW>
    w_log(end+1) = w; %#ok<AGROW>
    xg_log(end+1) = x_G; %#ok<AGROW>
    yg_log(end+1) = y_G; %#ok<AGROW>

    waitfor(loopRate);
end

velMsg.linear.x = 0.0;
velMsg.angular.z = 0.0;
send(velPub, velMsg);
disp("Robot stopped safely.");

figure('Color', 'w', 'Name', 'Trajectory');
plot(x_log, y_log, 'b', 'LineWidth', 2); hold on; grid on; axis equal;
if mode > 1
    plot(xg_log, yg_log, 'r--', 'LineWidth', 1.8);
    legend('Robot Path', 'Goal Path', 'Location', 'best');
else
    plot(0, 0, 'rx', 'MarkerSize', 10, 'LineWidth', 2);
    legend('Robot Path', 'Goal Pose (0,0)', 'Location', 'best');
end
xlabel("X Position [m]"); ylabel("Y Position [m]");
title(['Robot Trajectory (Mode ', num2str(mode), ')']);

figure('Color', 'w', 'Name', 'State Variables');
subplot(2, 2, 1);
plot(t_log, rho_log, 'k', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('\rho [m]'); grid on; title('Distance to Goal (\rho)');

subplot(2, 2, 2);
plot(t_log, rad2deg(alpha_log), 'r', 'LineWidth', 1.2); hold on;
plot(t_log, rad2deg(beta_log), 'b', 'LineWidth', 1.2);
xlabel('Time [s]'); ylabel('Angle [deg]'); grid on; legend('\alpha', '\beta');
title('Error Angles \alpha & \beta');

subplot(2, 2, 3);
plot(t_log, v_log, 'b', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('v [m/s]'); grid on; title('Linear Velocity v');

subplot(2, 2, 4);
plot(t_log, w_log, 'm', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('\omega [rad/s]'); grid on; title('Angular Velocity \omega');
