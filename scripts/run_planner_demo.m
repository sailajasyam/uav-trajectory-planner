%% 3D UAV Path Planning & Minimum-Snap Trajectory Demo
clear; clc; close all;
rng(42);

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

start_pt = [0, 0, 1];
goal_pt  = [10, 10, 4];
bounds   = [-1, -1, 0.5; 12, 12, 6];

% Spherical obstacles: [cx, cy, cz, radius]
obstacles = [
    3.5, 3.0, 2.0, 1.3;
    6.5, 6.0, 2.8, 1.5;
    4.5, 7.5, 2.5, 1.1;
    8.0, 3.5, 2.2, 1.0
];

% 1. Plan obstacle-free waypoints using 3D RRT*
waypoints = rrt_star_3d(start_pt, goal_pt, obstacles, bounds, 800);

% 2. Allocate segment times proportional to distance
seg_dists = vecnorm(diff(waypoints), 2, 2);
seg_times = max(seg_dists / 1.8, 0.8);

% 3. Generate smooth minimum-snap trajectory
[t_vec, pos, vel, acc] = min_snap_trajectory(waypoints, seg_times, 0.02);

% 4. Visualize 3D path & obstacles
figure('Name', 'UAV 3D RRT* + Minimum-Snap Trajectory', 'Color', 'w');
hold on; grid on; view(35, 25);
[sx, sy, sz] = sphere(20);
for i = 1:size(obstacles, 1)
    c = obstacles(i, 1:3); r = obstacles(i, 4);
    surf(c(1)+r*sx, c(2)+r*sy, c(3)+r*sz, 'FaceAlpha', 0.35, 'EdgeColor', 'none', 'FaceColor', [0.85 0.2 0.2]);
end
plot3(waypoints(:,1), waypoints(:,2), waypoints(:,3), 'ko--', 'LineWidth', 1.2, 'DisplayName', 'RRT* Waypoints');
plot3(pos(:,1), pos(:,2), pos(:,3), 'b-', 'LineWidth', 2.2, 'DisplayName', 'Min-Snap Trajectory');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('3D UAV Obstacle-Free Minimum-Snap Trajectory');
legend('Location', 'best');
