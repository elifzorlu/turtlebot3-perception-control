% aruco_detector.m
clear; close all; clc;
clear node camSub;

setenv('ROS_DOMAIN_ID', '37');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');

load('camera_parameters.mat', 'cameraParams');
intrinsics = cameraParams.Intrinsics;

markerSize = 0.14;
dc = 0.072;
dictionary = "DICT_5X5_250";

camSub = ros2subscriber(node, "/image_raw/compressed", "sensor_msgs/CompressedImage");

fig = figure('Name', 'ArUco Marker Pose Estimation');
axImg = axes(fig);
hImg = imshow(zeros(480, 640, 3, 'uint8'), 'Parent', axImg);
hold(axImg, 'on');
hBoxes = plot(axImg, nan, nan, 'g-', 'LineWidth', 2);
hTexts = text(axImg, nan(0, 1), nan(0, 1), '', ...
    'Color', 'yellow', 'FontSize', 10, 'FontWeight', 'bold', ...
    'BackgroundColor', 'black', 'Margin', 2);
hold(axImg, 'off');

runDuration = 120;
t0 = tic;
targetCount = 10;
logData = nan(targetCount, 5);
sampleIdx = 0;
statsPrinted = false;

while toc(t0) < runDuration
    try
        msg = receive(camSub, 3);
        img = rosReadImage(msg);
    catch
        drawnow limitrate;
        continue;
    end

    ids = [];
    locs = [];
    poses = rigidtform3d.empty;

    try
        [ids, locs, poses] = readArucoMarker(img, dictionary, intrinsics, markerSize);
    catch ME
        if ~strcmp(ME.identifier, 'MATLAB:badsubscript')
            rethrow(ME);
        end
    end

    set(hImg, 'CData', img);
    delete(hTexts);
    hTexts = gobjects(0);

    if ~isempty(ids)
        boxX = [];
        boxY = [];

        for k = 1:numel(ids)
            if ndims(locs) == 3
                c = locs(:, :, k);
            else
                c = locs;
            end
            cClosed = [c; c(1, :)];
            boxX = [boxX; cClosed(:, 1); NaN]; %#ok<AGROW>
            boxY = [boxY; cClosed(:, 2); NaN]; %#ok<AGROW>

            t = poses(k).Translation;
            tx = t(1);
            tz = t(3);

            xm_R = tz + dc;
            ym_R = -tx;

            l_px = 0.5 * (norm(c(2, :) - c(1, :)) + norm(c(4, :) - c(3, :)));
            zc_eq2 = (intrinsics.FocalLength(1) * markerSize) / l_px;

            if sampleIdx < targetCount
                sampleIdx = sampleIdx + 1;
                logData(sampleIdx, :) = [xm_R, ym_R, t(3), zc_eq2, l_px];
                fprintf('Sample %2d/%2d | xm_R=%.4f m | ym_R=%.4f m | tz=%.4f m | Eq2=%.4f m | l_px=%.1f px\n', ...
                    sampleIdx, targetCount, xm_R, ym_R, t(3), zc_eq2, l_px);

                if sampleIdx == targetCount && ~statsPrinted
                    statsPrinted = true;
                    fprintf('--- 10-Sample Summary ---\n');
                    fprintf('Mean (xm_R, ym_R): (%.4f, %.4f) m | Std (xm_R, ym_R): (%.4f, %.4f) m\n', ...
                        mean(logData(:, 1)), mean(logData(:, 2)), std(logData(:, 1)), std(logData(:, 2)));
                    fprintf('Mean tz: %.4f m | Mean Eq2: %.4f m | Mean l_px: %.1f px\n', ...
                        mean(logData(:, 3)), mean(logData(:, 4)), mean(logData(:, 5)));
                end
            end

            labelStr = sprintf('ID %d | (%.2f, %.2f) m | tz=%.2f | Eq2=%.2f', ...
                ids(k), xm_R, ym_R, tz, zc_eq2);

            hNew = text(axImg, c(1, 1), max(15, c(1, 2) - 10), labelStr, ...
                'Color', 'yellow', 'FontSize', 9, 'FontWeight', 'bold', ...
                'BackgroundColor', 'black', 'Margin', 2);
            hTexts(end+1) = hNew; %#ok<AGROW>
        end

        set(hBoxes, 'XData', boxX, 'YData', boxY);
    else
        set(hBoxes, 'XData', nan, 'YData', nan);
    end

    drawnow limitrate;
end
