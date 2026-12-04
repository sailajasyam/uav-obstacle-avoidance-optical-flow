%% 3D Vertical & Lateral Optical Flow UAV Avoidance Demo
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

pos  = [0, 0, 2.0];
vel  = [1.5, 0, 0];
goal = [18, 2, 3.0];

% 3D spherical obstacles [cx, cy, cz, radius]
obstacles_3d = [
    4.5,  0.2, 2.1, 1.1;
    8.0, -0.5, 2.5, 1.3;
   11.5,  1.2, 2.8, 1.2;
   14.5,  1.5, 2.6, 1.0
];

dt = 0.05;
N  = 240;
traj = zeros(N, 3);
v_cruise = 2.5;

for k = 1:N
    traj(k, :) = pos;
    [flow_lat, flow_vert, ttc] = optical_flow_3d(pos, vel, obstacles_3d, 40);

    to_goal = goal - pos;
    if norm(to_goal) < 0.35
        traj = traj(1:k, :);
        break;
    end
    dir_goal = to_goal / norm(to_goal);

    yaw = atan2(vel(2), vel(1));
    n_left = [-sin(yaw), cos(yaw), 0];
    n_up   = [0, 0, 1];

    v_lat  = 1.4 * (flow_lat(2) - flow_lat(1)) * n_left;
    v_vert = 1.6 * (flow_vert(2) - flow_vert(1)) * n_up;
    scale  = min(1.0, max(0.25, ttc / 1.8));

    v_cmd = v_cruise * scale * dir_goal + v_lat + v_vert;
    if norm(v_cmd) > v_cruise
        v_cmd = v_cruise * (v_cmd / norm(v_cmd));
    end

    vel = vel + 4.0 * (v_cmd - vel) * dt;
    pos = pos + vel * dt;
end

figure('Name', '3D Optical Flow Avoidance', 'Color', 'w');
hold on; grid on; view(35, 25);
[sx, sy, sz] = sphere(18);
for i = 1:size(obstacles_3d, 1)
    c = obstacles_3d(i, 1:3); r = obstacles_3d(i, 4);
    surf(c(1)+r*sx, c(2)+r*sy, c(3)+r*sz, 'FaceAlpha', 0.35, 'EdgeColor', 'none', 'FaceColor', [0.85 0.25 0.25]);
end
plot3(traj(:,1), traj(:,2), traj(:,3), 'b-', 'LineWidth', 2.0, 'DisplayName', '3D UAV Path');
plot3(goal(1), goal(2), goal(3), 'g*', 'MarkerSize', 10, 'DisplayName', 'Goal');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('3D Lateral + Vertical Optical Flow Obstacle Avoidance');
legend('Location', 'best');
