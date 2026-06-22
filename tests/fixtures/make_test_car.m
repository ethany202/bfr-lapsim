function car = make_test_car()
% Deterministic car struct for unit testing.
% Parameters match r1.3 defaults, pinned to known values.
% Requires makeCar2 and the torque_curve.xlsx to be on the path.
    car = makeCar2( ...
        230, ...    % mass [kg]
        0.35, ...   % h_cg [m]
        1.245, ...  % tw [m] (default — relspd = 0)
        1.575, ...  % wb [m]
        0.48, ...   % wdf (front weight fraction)
        0.55, ...   % LLTD (front lateral load transfer fraction)
        2.5, ...    % ClA [m^2]
        0.6, ...    % CdA [m^2]
        0.4, ...    % CoP (front aero fraction)
        "", ...     % torque_file (auto-locate relative to makeCar2.m)
        40/11, ...  % finalGear
        1.0, ...    % powerMultiplier
        40000, ...  % rgf — front roll stiffness [N/m]
        0 ...       % iag — camber gain [rad] (stored but unused)
    );
end
