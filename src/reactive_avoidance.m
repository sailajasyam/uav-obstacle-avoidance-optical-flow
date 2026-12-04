function v_cmd = reactive_avoidance(pos, vel, goal, flow_left, flow_right, ttc_front, v_cruise)
% REACTIVE_AVOIDANCE Optical-flow-balanced reactive UAV velocity controller.
%
% Balances left/right optical flow to steer through gaps while slowing or
% deflecting when front time-to-collision (TTC) drops below a threshold.

    if nargin < 7 || isempty(v_cruise), v_cruise = 2.5; end

    to_goal = goal - pos;
    d_goal = norm(to_goal);
    if d_goal < 0.2
        v_cmd = [0, 0];
        return;
    end

    dir_goal = to_goal / d_goal;
    heading  = atan2(vel(2), vel(1));
    if norm(vel) < 1e-3
        heading = atan2(dir_goal(2), dir_goal(1));
    end

    % Lateral normal vector (left of heading)
    n_left = [-sin(heading), cos(heading)];

    % Optical flow balance: steer away from higher optical flow
    k_flow = 1.4;
    v_lat  = k_flow * (flow_right - flow_left) * n_left;

    % TTC speed modulation & emergency deflection
    ttc_thresh = 1.8;
    speed_scale = min(1.0, max(0.25, ttc_front / ttc_thresh));
    if ttc_front < 1.0
        v_lat = v_lat + 1.5 * sign(flow_right - flow_left + 1e-3) * n_left;
    end

    v_des = v_cruise * speed_scale * dir_goal + v_lat;
    if norm(v_des) > v_cruise
        v_des = v_cruise * (v_des / norm(v_des));
    end
    v_cmd = v_des;
end
