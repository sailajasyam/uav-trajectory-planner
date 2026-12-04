%% Dynamic Moving-Obstacle Receding-Horizon 3D Replanning Demo
clear; clc; close all;
rng(7);

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

pos     = [0, 0, 1.5];
goal_pt = [12, 12, 3.5];
bounds  = [-1, -1, 0.5; 14, 14, 6];

% Moving obstacles: initial positions, velocities, radii
obs_pos = [4.0, 5.5, 2.2;  7.5, 4.0, 2.5;  6.0, 9.0, 3.0];
obs_vel = [0.4, -0.5, 0.0; -0.3, 0.6, 0.0;  0.2, -0.4, 0.1];
obs_rad = [1.0; 1.1; 0.9];

dt = 0.1;
N  = 120;
traj = zeros(N, 3);
uav_speed = 2.0;

for k = 1:N
    traj(k, :) = pos;
    [wps, ~] = dynamic_replan_3d(pos, goal_pt, obs_pos, obs_vel, obs_rad, bounds, 1.5);

    next_wp = wps(min(2, size(wps, 1)), :);
    dir = next_wp - pos;
    if norm(dir) > 1e-4
        pos = pos + min(uav_speed * dt, norm(dir)) * (dir / norm(dir));
    end

    % Advance moving obstacles
    obs_pos = obs_pos + obs_vel * dt;

    if norm(goal_pt - pos) < 0.35
        traj = traj(1:k, :);
        break;
    end
end

figure('Name', 'Dynamic Moving Obstacles 3D Replanning', 'Color', 'w');
hold on; grid on; view(35, 25);
plot3(traj(:,1), traj(:,2), traj(:,3), 'b-', 'LineWidth', 2.0, 'DisplayName', 'UAV Replanned Path');
plot3(goal_pt(1), goal_pt(2), goal_pt(3), 'g*', 'MarkerSize', 10, 'DisplayName', 'Goal');
scatter3(obs_pos(:,1), obs_pos(:,2), obs_pos(:,3), 180, 'r', 'filled', 'DisplayName', 'Final Obstacle Positions');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Receding-Horizon 3D RRT* with Moving Obstacles');
legend('Location', 'best');
