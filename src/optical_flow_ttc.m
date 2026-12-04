function [flow_left, flow_right, ttc_front] = optical_flow_ttc(pos, vel, obstacles, fov_deg)
% OPTICAL_FLOW_TTC Computes synthetic bilateral optical flow and front TTC.
%
% Inputs:
%   pos        - 1x2 UAV planar position [x, y]
%   vel        - 1x2 UAV velocity [vx, vy]
%   obstacles  - Mx3 cylindrical obstacles [cx, cy, radius]
%   fov_deg    - lateral sensor angle offset (deg), default 45
%
% Outputs:
%   flow_left  - left hemisphere optical flow magnitude (rad/s)
%   flow_right - right hemisphere optical flow magnitude (rad/s)
%   ttc_front  - estimated minimum time-to-collision ahead (s)

    if nargin < 4 || isempty(fov_deg), fov_deg = 45; end

    speed = norm(vel);
    if speed < 1e-4
        flow_left = 0; flow_right = 0; ttc_front = inf;
        return;
    end

    heading = atan2(vel(2), vel(1));
    ang_off = deg2rad(fov_deg);

    d_left  = ray_distance(pos, heading + ang_off, obstacles, 12.0);
    d_right = ray_distance(pos, heading - ang_off, obstacles, 12.0);
    d_front = ray_distance(pos, heading, obstacles, 12.0);

    % Optical flow ~ (v * sin(theta)) / d
    flow_left  = (speed * sin(ang_off)) / max(d_left, 0.2);
    flow_right = (speed * sin(ang_off)) / max(d_right, 0.2);
    ttc_front  = d_front / max(speed, 0.1);
end

function d_min = ray_distance(pos, angle, obstacles, max_range)
    d_min = max_range;
    dir = [cos(angle), sin(angle)];
    for i = 1:size(obstacles, 1)
        oc = obstacles(i, 1:2) - pos;
        r  = obstacles(i, 3);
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
