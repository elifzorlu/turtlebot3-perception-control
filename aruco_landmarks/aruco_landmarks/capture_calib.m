% capture_calib.m
clear; close all; clc;

setenv('ROS_DOMAIN_ID', '37');
setenv('ROS_LOCALHOST_ONLY', '0');
setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp');

node = ros2node('robot_client');
camSub = ros2subscriber(node, "/image_raw/compressed", "sensor_msgs/CompressedImage");

imgDir = "calib_images";
if ~exist(imgDir, "dir")
    mkdir(imgDir);
end

idx = 1;
fprintf("Hold the flat 24 mm checkerboard in view, then press ENTER to snap (type 'q' + ENTER to quit).\n");
while true
    cmd = input(sprintf("Frame %d [Enter = snap, q = quit]: ", idx), "s");
    if strcmpi(strtrim(cmd), "q")
        break;
    end
    try
        msg = receive(camSub, 3);
        img = rosReadImage(msg);
        filename = fullfile(imgDir, sprintf("img_%02d.png", idx));
        imwrite(img, filename);
        fprintf("Saved %s (%dx%d)\n", filename, size(img, 2), size(img, 1));
        idx = idx + 1;
    catch ME
        fprintf("Capture failed: %s\n", ME.message);
    end
end
