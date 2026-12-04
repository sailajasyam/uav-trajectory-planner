function [t_vec, pos, vel, acc] = min_snap_trajectory(waypoints, seg_times, dt)
% MIN_SNAP_TRAJECTORY Generates a smooth C^3 minimum-snap 7th-order trajectory.
%
% Inputs:
%   waypoints - Mx3 matrix of 3D waypoints
%   seg_times - (M-1)x1 vector of segment durations (s)
%   dt        - sampling step (s), default 0.02
%
% Outputs:
%   t_vec     - 1xK time vector
%   pos,vel,acc - Kx3 position, velocity, and acceleration profiles

    if nargin < 3 || isempty(dt), dt = 0.02; end
    M = size(waypoints, 1) - 1;
    assert(M >= 1 && numel(seg_times) == M, 'Invalid waypoints or seg_times.');

    t_vec = [];
    pos = []; vel = []; acc = [];
    t_offset = 0;

    for k = 1:M
        T = seg_times(k);
        % Estimate boundary velocities for smooth C^1 transition
        if k == 1
            v0 = zeros(1, 3);
        else
            v0 = 0.5 * ((waypoints(k+1,:) - waypoints(k,:))/T + ...
                        (waypoints(k,:) - waypoints(k-1,:))/seg_times(k-1));
        end
        if k == M
            v1 = zeros(1, 3);
        else
            v1 = 0.5 * ((waypoints(k+2,:) - waypoints(k+1,:))/seg_times(k+1) + ...
                        (waypoints(k+1,:) - waypoints(k,:))/T);
        end

        ts = (0:dt:T)';
        if k < M, ts(end) = []; end

        p_seg = zeros(numel(ts), 3);
        v_seg = zeros(numel(ts), 3);
        a_seg = zeros(numel(ts), 3);

        for ax = 1:3
            % 7th-order polynomial matching pos, vel, zero acc/jerk at ends
            A = [
                1, 0,   0,     0,      0,       0,        0,         0;
                0, 1,   0,     0,      0,       0,        0,         0;
                0, 0,   2,     0,      0,       0,        0,         0;
                0, 0,   0,     6,      0,       0,        0,         0;
                1, T, T^2,   T^3,    T^4,     T^5,      T^6,       T^7;
                0, 1, 2*T, 3*T^2,  4*T^3,   5*T^4,    6*T^5,     7*T^6;
                0, 0,   2,   6*T, 12*T^2,  20*T^3,   30*T^4,    42*T^5;
                0, 0,   0,     6,   24*T,  60*T^2,  120*T^3,   210*T^4
            ];
            b = [waypoints(k, ax); v0(ax); 0; 0; waypoints(k+1, ax); v1(ax); 0; 0];
            c = A \ b;

            p_seg(:, ax) = c(1) + c(2)*ts + c(3)*ts.^2 + c(4)*ts.^3 + c(5)*ts.^4 + c(6)*ts.^5 + c(7)*ts.^6 + c(8)*ts.^7;
            v_seg(:, ax) = c(2) + 2*c(3)*ts + 3*c(4)*ts.^2 + 4*c(5)*ts.^3 + 5*c(6)*ts.^4 + 6*c(7)*ts.^5 + 7*c(8)*ts.^6;
            a_seg(:, ax) = 2*c(3) + 6*c(4)*ts + 12*c(5)*ts.^2 + 20*c(6)*ts.^3 + 30*c(7)*ts.^4 + 42*c(8)*ts.^5;
        end

        t_vec = [t_vec; t_offset + ts]; %#ok<AGROW>
        pos   = [pos; p_seg];           %#ok<AGROW>
        vel   = [vel; v_seg];           %#ok<AGROW>
        acc   = [acc; a_seg];           %#ok<AGROW>
        t_offset = t_offset + T;
    end
end
