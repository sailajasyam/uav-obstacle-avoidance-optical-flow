%% Optical Flow & TTC Reactive Obstacle Avoidance Demo
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

pos  = [0, 0];
vel  = [1.5, 0];
goal = [18, 2];

% Cluttered obstacle field: [cx, cy, radius]
obstacles = [
    4.0,  0.4, 0.9;
    7.0, -1.2, 1.0;
    9.5,  1.5, 1.1;
   12.0, -0.2, 0.9;
   14.5,  2.2, 1.0
];

dt = 0.05;
N  = 250;
traj = zeros(N, 2);
flow_hist = zeros(N, 2);

for k = 1:N
    traj(k, :) = pos;
    [fl, fr, ttc] = optical_flow_ttc(pos, vel, obstacles, 45);
    flow_hist(k, :) = [fl, fr];

    v_cmd = reactive_avoidance(pos, vel, goal, fl, fr, ttc, 2.5);
    vel = vel + 4.0 * (v_cmd - vel) * dt; % 1st-order velocity tracking
    pos = pos + vel * dt;

    if norm(goal - pos) < 0.3
        traj = traj(1:k, :);
        flow_hist = flow_hist(1:k, :);
        break;
    end
end

figure('Name', 'UAV Optical Flow Obstacle Avoidance', 'Color', 'w');
subplot(2,1,1); hold on; grid on; axis equal;
theta = linspace(0, 2*pi, 40);
for i = 1:size(obstacles, 1)
    fill(obstacles(i,1) + obstacles(i,3)*cos(theta), ...
         obstacles(i,2) + obstacles(i,3)*sin(theta), [0.85 0.25 0.25], 'FaceAlpha', 0.45);
end
plot(traj(:,1), traj(:,2), 'b-', 'LineWidth', 2.0, 'DisplayName', 'UAV Path');
plot(goal(1), goal(2), 'g*', 'MarkerSize', 10, 'DisplayName', 'Goal');
xlabel('X (m)'); ylabel('Y (m)'); title('Optical Flow Reactive Navigation');
legend('Location', 'best');

subplot(2,1,2); hold on; grid on;
plot(flow_hist(:,1), 'LineWidth', 1.3, 'DisplayName', 'Left Flow');
plot(flow_hist(:,2), 'LineWidth', 1.3, 'DisplayName', 'Right Flow');
xlabel('Step'); ylabel('Optical Flow (rad/s)'); legend('Location', 'best');
