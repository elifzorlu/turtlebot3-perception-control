% landmark_mapper.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '37');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client', 37);

load('camera_parameters.mat', 'cameraParams');
intrinsics = cameraParams.Intrinsics;

markerSize = 0.14;
dc = 0.08;
dictionary = "DICT_5X5_250";

camSub = ros2subscriber(node, "/image_raw/compressed", "sensor_msgs/CompressedImage");
jointSub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState", "Reliability", "besteffort");
jointMsg = receive(jointSub, 10);

x = 0.0;
y = 0.0;
theta = 0.0;

R_w = 0.033;
L_w = 0.287;
d_max = 2.0;

[prevEl, prevEr] = extractWheelAngles(jointMsg);

trajX = x;
trajY = y;
sightingsMap = containers.Map('KeyType', 'double', 'ValueType', 'any');

fig = figure('Name', 'Live Visual Landmark Map');
axMap = axes(fig);
hold(axMap, 'on');
grid(axMap, 'on');
axis(axMap, 'equal');
xlabel(axMap, 'X_I [m]');
ylabel(axMap, 'Y_I [m]');
title(axMap, 'Live Visual Landmark Map (Inertial Frame)');

hTraj = plot(axMap, trajX, trajY, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Odometry Path');
hRobot = plot(axMap, x, y, 'bo', 'MarkerSize', 7, 'MarkerFaceColor', 'c', 'DisplayName', 'Robot');
hRaw = plot(axMap, nan, nan, 'r.', 'MarkerSize', 8, 'DisplayName', 'Raw Sightings');
hMean = plot(axMap, nan, nan, 'kp', 'MarkerSize', 11, 'MarkerFaceColor', 'y', 'DisplayName', 'Per-ID Mean');
hLabels = gobjects(0);
legend(axMap, 'Location', 'bestoutside');

runDuration = 120;
t0 = tic;

while toc(t0) < runDuration
    try
        jointMsg = receive(jointSub, 0.2);
        [currEl, currEr] = extractWheelAngles(jointMsg);

        dEl = wrapToPiLocal(currEl - prevEl);
        dEr = wrapToPiLocal(currEr - prevEr);
        prevEl = currEl;
        prevEr = currEr;

        Dr = R_w * dEr;
        Dl = R_w * dEl;
        Dc = 0.5 * (Dr + Dl);
        dTheta = (Dr - Dl) / L_w;

        x = x + Dc * cos(theta + 0.5 * dTheta);
        y = y + Dc * sin(theta + 0.5 * dTheta);
        theta = theta + dTheta;

        trajX(end+1) = x; %#ok<AGROW>
        trajY(end+1) = y; %#ok<AGROW>
    catch
    end

    ids = [];
    locs = [];
    poses = rigidtform3d.empty;

    try
        imgMsg = receive(camSub, 0.2);
        img = rosReadImage(imgMsg);
        [ids, locs, poses] = readArucoMarker(img, dictionary, intrinsics, markerSize);
    catch ME
        if ~strcmp(ME.identifier, 'MATLAB:badsubscript')
        end
    end

    if ~isempty(ids)
        cTh = cos(theta);
        sTh = sin(theta);

        for k = 1:numel(ids)
            id = double(ids(k));
            t = poses(k).Translation;

            xm_R = t(3) + dc;
            ym_R = -t(1);
            dist_R = hypot(xm_R, ym_R);

            if dist_R <= d_max
                xm_I = x + cTh * xm_R - sTh * ym_R;
                ym_I = y + sTh * xm_R + cTh * ym_R;

                if isKey(sightingsMap, id)
                    pts = sightingsMap(id);
                    pts(end+1, :) = [xm_I, ym_I]; %#ok<AGROW>
                    sightingsMap(id) = pts;
                else
                    sightingsMap(id) = [xm_I, ym_I];
                end
            end
        end
    end

    set(hTraj, 'XData', trajX, 'YData', trajY);
    set(hRobot, 'XData', x, 'YData', y);

    [allRawX, allRawY, meanX, meanY, idList] = summarizeSightings(sightingsMap);
    set(hRaw, 'XData', allRawX, 'YData', allRawY);
    set(hMean, 'XData', meanX, 'YData', meanY);

    delete(hLabels);
    hLabels = gobjects(numel(idList), 1);
    for i = 1:numel(idList)
        hLabels(i) = text(axMap, meanX(i) + 0.04, meanY(i) + 0.04, ...
            sprintf('ID %d', idList(i)), 'FontWeight', 'bold', 'Color', 'k');
    end

    drawnow limitrate;
end

fprintf('\n=== Final Landmark Summary ===\n');
keysCell = keys(sightingsMap);
for i = 1:numel(keysCell)
    id = keysCell{i};
    pts = sightingsMap(id);
    mu = mean(pts, 1);
    sd = std(pts, 0, 1);
    fprintf('Marker ID %d (N=%d): Mean = (%.3f, %.3f) m | Std = (%.3f, %.3f) m\n', ...
        id, size(pts, 1), mu(1), mu(2), sd(1), sd(2));
end

function [el, er] = extractWheelAngles(msg)
    pos = double(msg.position);
    el = pos(1);
    er = pos(2);
end

function ang = wrapToPiLocal(ang)
    ang = mod(ang + pi, 2*pi) - pi;
end

function [rawX, rawY, meanX, meanY, idList] = summarizeSightings(sMap)
    rawX = [];
    rawY = [];
    meanX = [];
    meanY = [];
    idList = [];

    if isempty(sMap) || sMap.Count == 0
        return;
    end

    ks = keys(sMap);
    for idx = 1:numel(ks)
        id = ks{idx};
        pts = sMap(id);
        rawX = [rawX; pts(:, 1)]; %#ok<AGROW>
        rawY = [rawY; pts(:, 2)]; %#ok<AGROW>
        mu = mean(pts, 1);
        meanX(end+1, 1) = mu(1); %#ok<AGROW>
        meanY(end+1, 1) = mu(2); %#ok<AGROW>
        idList(end+1, 1) = id; %#ok<AGROW>
    end
end
