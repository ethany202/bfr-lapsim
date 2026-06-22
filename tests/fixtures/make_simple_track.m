function track = make_simple_track()
% Returns a [lengths, curvatures] matrix suitable for passing directly to lap().
% Layout: 50 m straight (curvature=0) + 47 m half-circle at R=15 m.
%
% Usage:
%   track = make_simple_track();
%   [lapTime, dat] = lap(car, ggv, track, 0);  % open loop

    n_straight = 50;
    straight = [ones(n_straight, 1), zeros(n_straight, 1)];

    arc_R = 15;                           % [m]
    n_arc = round(pi * arc_R);            % ~47 points, 1 m each
    arc = [ones(n_arc, 1), ones(n_arc, 1) / arc_R];

    track = [straight; arc];
end
