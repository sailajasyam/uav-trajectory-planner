function path = rrt_star_3d(start_pt, goal_pt, obstacles, bounds, max_iter)
% RRT_STAR_3D 3D RRT* path planner with spherical obstacle avoidance.
%
% Inputs:
%   start_pt  - 1x3 start position [x, y, z]
%   goal_pt   - 1x3 goal position [x, y, z]
%   obstacles - Nx4 matrix [cx, cy, cz, radius]
%   bounds    - 2x3 workspace bounds [xmin ymin zmin; xmax ymax zmax]
%   max_iter  - maximum tree iterations (default: 600)
%
% Output:
%   path      - Mx3 waypoint matrix from start to goal

    if nargin < 5 || isempty(max_iter)
        max_iter = 600;
    end

    step_size = 1.2;
    rewire_r  = 2.5;
    goal_tol  = 1.2;

    nodes = start_pt;
    parent = 0;
    cost = 0;

    for iter = 1:max_iter
        if rand() < 0.15
            q_rand = goal_pt;
        else
            q_rand = bounds(1,:) + rand(1,3) .* (bounds(2,:) - bounds(1,:));
        end

        dists = vecnorm(nodes - q_rand, 2, 2);
        [~, idx_near] = min(dists);
        q_near = nodes(idx_near, :);

        dir = q_rand - q_near;
        d = norm(dir);
        if d < 1e-6, continue; end
        q_new = q_near + min(step_size, d) * (dir / d);

        if ~is_segment_free(q_near, q_new, obstacles)
            continue;
        end

        % Choose best parent in neighborhood
        near_ids = find(vecnorm(nodes - q_new, 2, 2) <= rewire_r);
        best_parent = idx_near;
        best_cost = cost(idx_near) + norm(q_new - q_near);

        for j = 1:numel(near_ids)
            nid = near_ids(j);
            c_try = cost(nid) + norm(q_new - nodes(nid, :));
            if c_try < best_cost && is_segment_free(nodes(nid, :), q_new, obstacles)
                best_parent = nid;
                best_cost = c_try;
            end
        end

        new_idx = size(nodes, 1) + 1;
        nodes(new_idx, :) = q_new;
        parent(new_idx, 1) = best_parent;
        cost(new_idx, 1) = best_cost;

        % Rewire neighbors
        for j = 1:numel(near_ids)
            nid = near_ids(j);
            c_try = best_cost + norm(nodes(nid, :) - q_new);
            if c_try < cost(nid) && is_segment_free(q_new, nodes(nid, :), obstacles)
                parent(nid) = new_idx;
                cost(nid) = c_try;
            end
        end

        if norm(q_new - goal_pt) <= goal_tol && is_segment_free(q_new, goal_pt, obstacles)
            goal_idx = size(nodes, 1) + 1;
            nodes(goal_idx, :) = goal_pt;
            parent(goal_idx, 1) = new_idx;
            path = backtrack_path(nodes, parent, goal_idx);
            return;
        end
    end

    % Fallback: connect closest node to goal
    [~, idx_closest] = min(vecnorm(nodes - goal_pt, 2, 2));
    path = [backtrack_path(nodes, parent, idx_closest); goal_pt];
end

function free = is_segment_free(p1, p2, obstacles)
    free = true;
    if isempty(obstacles), return; end
    s = linspace(0, 1, 15)';
    pts = p1 + s .* (p2 - p1);
    for i = 1:size(obstacles, 1)
        c = obstacles(i, 1:3);
        r = obstacles(i, 4) + 0.35; % safety margin
        if any(vecnorm(pts - c, 2, 2) <= r)
            free = false;
            return;
        end
    end
end

function path = backtrack_path(nodes, parent, idx)
    path = nodes(idx, :);
    while parent(idx) > 0
        idx = parent(idx);
        path = [nodes(idx, :); path]; %#ok<AGROW>
    end
end
