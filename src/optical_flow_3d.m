function [flow_lat, flow_vert, ttc_front] = optical_flow_3d(pos, vel, obstacles_3d, fov_deg)
% OPTICAL_FLOW_3D Computes 3D lateral (left/right) and vertical (up/down) optical flow.
%
% Inputs:
%   pos          - 1x3 UAV position [x, y, z]
%   vel          - 1x3 UAV velocity [vx, vy, vz]
%   obstacles_3d - Mx4 spherical obstacles [cx, cy, cz, radius]
%   fov_deg      - sensor offset angle (deg), default 40
%
% Outputs:
%   flow_lat     - 1x2 [flow_left, flow_right]
%   flow_vert    - 1x2 [flow_up, flow_down]
%   ttc_front    - minimum forward time-to-collision (s)

    if nargin < 4 || isempty(fov_deg), fov_deg = 40; end
    speed = norm(vel);
    if speed < 1e-4
        flow_lat = [0, 0]; flow_vert = [0, 0]; ttc_front = inf;
        return;
    end

    f = vel / speed;
    yaw = atan2(f(2), f(1));
    ang = deg2rad(fov_deg);

    dir_front = f;
    dir_left  = [cos(yaw + ang), sin(yaw + ang), f(3)]; dir_left  = dir_left / norm(dir_left);
    dir_right = [cos(yaw - ang), sin(yaw - ang), f(3)]; dir_right = dir_right / norm(dir_right);
    dir_up    = f + [0, 0, tan(ang)]; dir_up   = dir_up / norm(dir_up);
    dir_down  = f - [0, 0, tan(ang)]; dir_down = dir_down / norm(dir_down);

    d_f = ray_sphere_3d(pos, dir_front, obstacles_3d, 12.0);
    d_l = ray_sphere_3d(pos, dir_left,  obstacles_3d, 12.0);
    d_r = ray_sphere_3d(pos, dir_right, obstacles_3d, 12.0);
    d_u = ray_sphere_3d(pos, dir_up,    obstacles_3d, 12.0);
    d_d = ray_sphere_3d(pos, dir_down,  obstacles_3d, 12.0);

    s_ang = sin(ang);
    flow_lat  = [speed * s_ang / max(d_l, 0.25), speed * s_ang / max(d_r, 0.25)];
    flow_vert = [speed * s_ang / max(d_u, 0.25), speed * s_ang / max(d_d, 0.25)];
    ttc_front = d_f / max(speed, 0.1);
end

function d_min = ray_sphere_3d(pos, dir, obstacles, max_range)
    d_min = max_range;
    for i = 1:size(obstacles, 1)
        oc = obstacles(i, 1:3) - pos;
        r  = obstacles(i, 4);
        proj = dot(oc, dir);
        if proj > 0 && proj < d_min
            perp2 = dot(oc, oc) - proj^2;
            if perp2 < r^2
                d_hit = proj - sqrt(r^2 - perp2);
                if d_hit > 0 && d_hit < d_min
                    d_min = d_hit;
                end
            end
        end
    end
end
