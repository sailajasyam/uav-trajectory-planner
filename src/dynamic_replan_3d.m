function [waypoints, replan_flag] = dynamic_replan_3d(pos, goal_pt, obs_pos, obs_vel, obs_rad, bounds, horizon_t)
% DYNAMIC_REPLAN_3D Receding-horizon 3D RRT* replanning for moving obstacles.
%
% Predicts obstacle positions over lookahead horizon_t and triggers RRT*
% replanning if any predicted obstacle intersects a straight-line path.

    if nargin < 7 || isempty(horizon_t), horizon_t = 1.5; end

    % Inflate obstacle radii with predicted motion sweep
    obs_pred = obs_pos + 0.5 * horizon_t * obs_vel;
    eff_rad  = obs_rad + 0.5 * horizon_t * vecnorm(obs_vel, 2, 2);
    obstacles = [obs_pred, eff_rad];

    % Check if direct line-of-sight is blocked
    s = linspace(0, 1, 20)';
    los_pts = pos + s .* (goal_pt - pos);
    replan_flag = false;
    for i = 1:size(obstacles, 1)
        if any(vecnorm(los_pts - obstacles(i, 1:3), 2, 2) <= obstacles(i, 4) + 0.4)
            replan_flag = true;
            break;
        end
    end

    if replan_flag
        waypoints = rrt_star_3d(pos, goal_pt, obstacles, bounds, 400);
    else
        waypoints = [pos; goal_pt];
    end
end
