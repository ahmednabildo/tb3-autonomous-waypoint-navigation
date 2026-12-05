clc;
clear;
close all;

%% 0. Choose where the controller gets its waypoints from
% "file"  : waypoints are read directly from waypoints.txt (as in assignment2.m)
% "topic" : waypoints are published on /waypoints and received by the controller
%
% Run this script twice, once with each source, resetting the Gazebo
% simulation in between so both runs start from the same pose. Each run
% saves its results, and section 13 compares the two runs once both exist.
waypointSource = "topic";

%% 1. Load waypoint file
filePath = fullfile(pwd, 'waypoints.txt');
lines = readlines(filePath);

%% 2. Initialize the two matrices
turtlesim = [];
turtlebot3 = [];

robot = "";

%% 3. Extract the waypoints
for i = 1:length(lines)

    line = strtrim(lines(i));

    % Identify the current robot
    if startsWith(line, "turtlesim")
        robot = "turtlesim";
        continue;

    elseif startsWith(line, "turtlebot3")
        robot = "turtlebot3";
        continue;
    end

    % Remove comments
    line = strtrim(extractBefore(line + "#", "#"));

    % Extract x, y and theta
    parts = regexp(char(line), ...
        '^(?:init|\d+)\s+([^;]+);([^;]+);([^;]+)$', ...
        'tokens', 'once');

    if isempty(parts)
        continue;
    end

    % Convert coordinates to numbers
    x = str2double(strrep(strtrim(parts{1}), ',', '.'));
    y = str2double(strrep(strtrim(parts{2}), ',', '.'));

    % Convert theta expressions containing pi
    thetaExpr = strtrim(parts{3});
    thetaExpr = regexprep(thetaExpr, '(\d)pi', '$1*pi');
    theta = str2num(thetaExpr);

    % Store the waypoint
    waypoint = [x, y, theta];

    if robot == "turtlesim"
        turtlesim = [turtlesim; waypoint];

    elseif robot == "turtlebot3"
        turtlebot3 = [turtlebot3; waypoint];
    end

end

%% 4. Separate initial conditions from target waypoints
turtlebot3_initial = turtlebot3(1, :);
file_waypoints = turtlebot3(2:end, :);

%% 5. Publish the waypoints on /waypoints
% In ROS 2 a topic exists as soon as a node publishes on it, so creating
% the topic and publishing the waypoints is a single step.
publisherNode = ros2node('/waypoint_publisher');

waypointPub = ros2publisher(publisherNode, '/waypoints', 'geometry_msgs/PoseArray');

waypointMsg = ros2message('geometry_msgs/PoseArray');
waypointMsg.header.stamp = ros2time(publisherNode, 'now');
waypointMsg.header.frame_id = 'odom';

poses = repmat(ros2message('geometry_msgs/Pose'), size(file_waypoints, 1), 1);
for i = 1:size(file_waypoints, 1)
    poses(i).position.x = file_waypoints(i, 1);
    poses(i).position.y = file_waypoints(i, 2);

    % Convert yaw to a quaternion; eul2quat returns [w x y z].
    q = eul2quat([file_waypoints(i, 3), 0, 0], 'ZYX');
    poses(i).orientation.w = q(1);
    poses(i).orientation.x = q(2);
    poses(i).orientation.y = q(3);
    poses(i).orientation.z = q(4);
end
waypointMsg.poses = poses;

% The message is sent in section 7, once the controller has subscribed.

%% 6. Create the ROS 2 node, odometry subscriber and command publisher
node = ros2node('/waypoint_controller');

odomSub = ros2subscriber(node, '/odom', 'nav_msgs/Odometry');

cmdPub = ros2publisher(node, '/cmd_vel','geometry_msgs/TwistStamped');

%% 7. Subscribe to /waypoints and wait for the list (topic version only)
if waypointSource == "topic"
    waypointSub = ros2subscriber(node, '/waypoints', 'geometry_msgs/PoseArray');

    % A volatile topic only delivers to subscribers that already exist, and
    % discovery between nodes takes a moment. Publish once per second until
    % the controller receives the list (ten-second timeout).
    received = false;
    for attempt = 1:10
        send(waypointPub, waypointMsg);
        [receivedMsg, received] = receive(waypointSub, 1);
        if received
            break;
        end
    end
    if ~received
        error('extraA:WaypointTimeout', ...
            'No /waypoints message received within ten seconds.');
    end

    % Turn the PoseArray back into a list of [x, y, yaw]
    turtlebot3_waypoints = zeros(numel(receivedMsg.poses), 3);
    for i = 1:numel(receivedMsg.poses)
        p = receivedMsg.poses(i);

        % ROS stores orientation as x, y, z, w; quat2eul expects [w x y z].
        q = p.orientation;
        eulerAngles = quat2eul([q.w, q.x, q.y, q.z], 'ZYX');

        turtlebot3_waypoints(i, :) = [p.position.x, p.position.y, eulerAngles(1)];
    end
else
    turtlebot3_waypoints = file_waypoints;
end

%% 8. Check the received waypoints against the file
% The yaw comes back from the quaternion wrapped to (-pi, pi], e.g. 3/2pi
% returns as -pi/2. Both describe the same heading, so compare wrapped angles.
positionDifference = abs(turtlebot3_waypoints(:, 1:2) - file_waypoints(:, 1:2));
headingDifference = abs(atan2(sin(turtlebot3_waypoints(:, 3) - file_waypoints(:, 3)), ...
    cos(turtlebot3_waypoints(:, 3) - file_waypoints(:, 3))));

fprintf('Waypoint source: %s\n', waypointSource);
fprintf('Max position difference to file: %.2e m\n', max(positionDifference(:)));
fprintf('Max heading difference to file:  %.2e rad\n', max(headingDifference));

%% Main: each controller call completes one target waypoint
trajectory = zeros(0, 3); % Columns: x, y, theta (radians)
commands = zeros(0, 3);   % Columns: odometry time (s), vcmd (m/s), omega (rad/s)
for i = 1:size(turtlebot3_waypoints, 1)
    xg = turtlebot3_waypoints(i, 1);
    yg = turtlebot3_waypoints(i, 2);
    thetag = turtlebot3_waypoints(i, 3);

    [vlinear, omega, reached, waypointTrajectory, waypointCommands] = ...
        turtlebot_controller(xg, yg, thetag, odomSub, cmdPub, node);
    trajectory = [trajectory; waypointTrajectory];
    commands = [commands; waypointCommands];
end

%% 9. Save the results of this run
time = commands(:, 1) - commands(1, 1); % Seconds since the first odometry sample
resultFile = fullfile(pwd, "extraA_results_" + waypointSource + ".mat");
save(resultFile, 'trajectory', 'commands', 'time', 'turtlebot3_waypoints');

%% 10. Plot the measured trajectory
figure('Name', "TurtleBot3 measured trajectory (" + waypointSource + ")");
plot(trajectory(:, 1), trajectory(:, 2), 'b-', 'LineWidth', 1.5);
hold on;
plot(turtlebot3_waypoints(:, 1), turtlebot3_waypoints(:, 2), ...
    'rx', 'MarkerSize', 8, 'LineWidth', 1.5);
hold off;
axis equal;
grid on;
xlabel('x (m)');
ylabel('y (m)');
title("TurtleBot3 measured trajectory (" + waypointSource + ")");
legend('Measured trajectory', 'Target waypoints', 'Location', 'best');

%% 11. Plot position, heading and velocity commands against simulation time
figure('Name', "TurtleBot3 pose and velocity commands (" + waypointSource + ")");

subplot(3, 2, 1);
plot(time, trajectory(:, 1), 'b-', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('x (m)');
title('x versus time');

subplot(3, 2, 2);
plot(time, trajectory(:, 2), 'b-', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('y (m)');
title('y versus time');

subplot(3, 2, [3, 4]);
plot(time, trajectory(:, 3), 'b-', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('\theta (rad)');
title('Heading versus time');

subplot(3, 2, 5);
stairs(time, commands(:, 2), 'b-', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('v_{cmd} (m/s)');
title('Commanded linear velocity');

subplot(3, 2, 6);
stairs(time, commands(:, 3), 'b-', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('\omega_{cmd} (rad/s)');
title('Commanded angular velocity');

%% 12. Load both runs if they exist
fileResults = fullfile(pwd, 'extraA_results_file.mat');
topicResults = fullfile(pwd, 'extraA_results_topic.mat');

if ~(isfile(fileResults) && isfile(topicResults))
    fprintf('Run the script with the other waypoint source to compare both runs.\n');
    return;
end

fileRun = load(fileResults);
topicRun = load(topicResults);

%% 13. Compare the trajectories of the file and topic runs
figure('Name', 'Trajectory comparison: file versus topic');
plot(fileRun.trajectory(:, 1), fileRun.trajectory(:, 2), 'b-', 'LineWidth', 3);
hold on;
plot(topicRun.trajectory(:, 1), topicRun.trajectory(:, 2), 'r--', 'LineWidth', 1.8);
plot(fileRun.turtlebot3_waypoints(:, 1), fileRun.turtlebot3_waypoints(:, 2), ...
    'kx', 'MarkerSize', 8, 'LineWidth', 1.5);
hold off;
axis equal;
grid on;
xlabel('x (m)');
ylabel('y (m)');
title('Measured trajectory: file versus topic');
legend('Waypoints from file', 'Waypoints from topic', 'Target waypoints', ...
    'Location', 'best');

%% 14. Compare the velocity commands of the file and topic runs
figure('Name', 'Command comparison: file versus topic');

subplot(2, 1, 1);
stairs(fileRun.time, fileRun.commands(:, 2), 'b-', 'LineWidth', 3);
hold on;
stairs(topicRun.time, topicRun.commands(:, 2), 'r--', 'LineWidth', 1.8);
hold off;
grid on;
xlabel('Time (s)');
ylabel('v_{cmd} (m/s)');
title('Commanded linear velocity: file versus topic');
legend('Waypoints from file', 'Waypoints from topic', 'Location', 'best');

subplot(2, 1, 2);
stairs(fileRun.time, fileRun.commands(:, 3), 'b-', 'LineWidth', 3);
hold on;
stairs(topicRun.time, topicRun.commands(:, 3), 'r--', 'LineWidth', 1.8);
hold off;
grid on;
xlabel('Time (s)');
ylabel('\omega_{cmd} (rad/s)');
title('Commanded angular velocity: file versus topic');
legend('Waypoints from file', 'Waypoints from topic', 'Location', 'best');

%% 15. Numerical comparison
% For each point of the topic trajectory, find the distance to the closest
% point of the file trajectory. Small values mean the two paths overlap.
pathDeviation = zeros(size(topicRun.trajectory, 1), 1);
for i = 1:size(topicRun.trajectory, 1)
    pathDeviation(i) = min(hypot(fileRun.trajectory(:, 1) - topicRun.trajectory(i, 1), ...
        fileRun.trajectory(:, 2) - topicRun.trajectory(i, 2)));
end

fprintf('\nComparison of file and topic runs\n');
fprintf('Duration (file / topic):      %.2f s / %.2f s\n', ...
    fileRun.time(end), topicRun.time(end));
fprintf('Samples (file / topic):       %d / %d\n', ...
    size(fileRun.trajectory, 1), size(topicRun.trajectory, 1));
fprintf('Mean path deviation:          %.4f m\n', mean(pathDeviation));
fprintf('Max path deviation:           %.4f m\n', max(pathDeviation));
fprintf('Final pose (file):  x = %.3f, y = %.3f, theta = %.3f\n', ...
    fileRun.trajectory(end, :));
fprintf('Final pose (topic): x = %.3f, y = %.3f, theta = %.3f\n', ...
    topicRun.trajectory(end, :));


%% 16. Controller function
function [vlinear, omega, reached, waypointTrajectory, waypointCommands] = ...
    turtlebot_controller(xg, yg, thetag, odomSub, cmdPub, node)
%TURTLEBOT_CONTROLLER Drive to one waypoint using ROS 2 odometry feedback.
%   xg, yg, thetag: target waypoint pose (metres, radians).
%   odomSub: ROS 2 subscriber for /odom, nav_msgs/Odometry.
%   cmdPub: ROS 2 publisher for /cmd_vel, geometry_msgs/TwistStamped.
%   node: ROS 2 node used to timestamp the command.
%   Current x, y and heading are read from /odom inside this function.
%   Loops internally and returns after position and final heading are reached.
%   waypointTrajectory contains one measured [x, y, theta] row per iteration.
%   waypointCommands contains matching [odometry time, vlinear, omega] rows.
%
%   Same controller as in assignment2.m. The node, subscriber and publisher
%   are created in extraA.m, section 6, before this function. Call once for
%   each waypoint:
%     [vlinear, omega, reached, waypointTrajectory, waypointCommands] = ...
%         turtlebot_controller(xg, yg, thetag, odomSub, cmdPub, node);

% Proportional gains and control constraints.
kpv = 0.1;
kptheta = 0.3;
vmax = 0.2;                  % m/s
omegaMax = 0.4;              % rad/s
positionTolerance = 0.05;    % m
headingTolerance = 0.005;     % rad, final heading tolerance
driveHeadingTolerance = 0.1; % rad, align before driving

waypointTrajectory = zeros(0, 3);
waypointCommands = zeros(0, 3);
reached = false;
while ~reached
    % Read a fresh odometry measurement (one-second timeout).
    [odomMsg, received] = receive(odomSub, 1);
    if ~received
        stopMsg = ros2message('geometry_msgs/TwistStamped');
        stopMsg.header.stamp = ros2time(node, 'now');
        send(cmdPub, stopMsg);
        error('turtlebot_controller:OdometryTimeout', ...
            'No fresh /odom message received within one second.');
    end

    x = odomMsg.pose.pose.position.x;
    y = odomMsg.pose.pose.position.y;

    % ROS stores orientation as x, y, z, w; quat2eul expects [w x y z].
    q = odomMsg.pose.pose.orientation;
    eulerAngles = quat2eul([q.w, q.x, q.y, q.z], 'ZYX');
    theta = eulerAngles(1); % ZYX returns [yaw pitch roll], in radians.

    waypointTrajectory(end + 1, :) = [x, y, theta];

    errorv = hypot(xg - x, yg - y);
    if errorv > positionTolerance
        % First face the waypoint, then drive towards it.
        desiredTheta = atan2(yg - y, xg - x);
        errortheta = atan2(sin(desiredTheta - theta), cos(desiredTheta - theta));

        vlinear = min(kpv * errorv, vmax);
        if abs(errortheta) > driveHeadingTolerance
            vlinear = 0;
        end
    else
        % Position reached: rotate in place to the requested final heading.
        vlinear = 0;
        errortheta = atan2(sin(thetag - theta), cos(thetag - theta));
        reached = abs(errortheta) <= headingTolerance;
    end

    % Saturate both clockwise and counterclockwise angular commands.
    omega = max(-omegaMax, min(kptheta * errortheta, omegaMax));
    if reached
        omega = 0;
    end

    % Fresh messages keep all unused linear/angular components at zero.
    cmdMsg = ros2message('geometry_msgs/TwistStamped');
    cmdMsg.header.stamp = ros2time(node, 'now');
    cmdMsg.twist.linear.x = vlinear;
    cmdMsg.twist.angular.z = omega;
    send(cmdPub, cmdMsg);

    % Use the odometry timestamp to pair each command with its measured pose.
    odomTime = double(odomMsg.header.stamp.sec) + ...
        double(odomMsg.header.stamp.nanosec) * 1e-9;
    waypointCommands(end + 1, :) = [odomTime, vlinear, omega];
end
end



% source /opt/ros/jazzy/setup.bash
% source ~/turtlebot3_ws/install/setup.bash
% export TURTLEBOT3_MODEL=burger
% export ROS_DOMAIN_ID=30
% ros2 launch turtlebot3_gazebo empty_world.launch.py
