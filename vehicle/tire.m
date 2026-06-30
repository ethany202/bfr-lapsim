function [Fy, Fx] = tire(Fz, IA, alpha)
% Pacejka-based tire model with load sensitivity, camber thrust, and
% friction ellipse coupling. Drop-in replacement for tire.m.
%
% Inputs (all SI, angles in radians):
%   Fz    - normal load [N]
%   IA    - inclination angle / camber (positive = top leaning outward) [rad]
%   alpha - slip angle (positive = left turn) [rad]
%
% Outputs:
%   Fy  - lateral force [N]
%   Fx  - peak longitudinal force capacity [N]
%
% Tuning targets:
%   mu_y0, k_y  -> match measured skidpad grip (Fy at ~1g, ~600 N load)
%   Ca0         -> match understeer gradient / handling balance
%   mu_x0, k_x  -> match braking distance / accel times
%   C           -> shape of Fy-alpha curve; higher C = sharper peak, faster falloff
%   Cgamma      -> camber thrust; calibrate from axle balance with roll camber enabled

    % Parameters — tune to TTC data or vehicle measurements

    Fz0    = 650;      % reference load [N] 
    mu_y0  = 1.85;      % peak lateral friction coefficient at Fz0
    k_y    = 0.00020;   % load sensitivity [1/N]: mu_y drops this much per N above Fz0
    mu_x0  = 1.90;      % peak longitudinal friction at Fz0
    k_x    = 0.00015;   % longitudinal load sensitivity [1/N]
    Ca0    = 22000;     % N/rad — dFy/dalpha at alpha=0, Fz=Fz0
    C      = 1.30;      % Pacejka shape factor
    Cgamma = 2000;      % Camber stiffness [N/rad]
    k_gamma = 0.80;     % Camber penalty [1/rad^2] — D is multiplied by (1 - k_gamma * IA^2)

    % Load-sensitive friction coefficients

    mu_y = mu_y0 - k_y * (Fz - Fz0);
    mu_y = max(mu_y, 0.80);     % floor: model is not valid at very light loads
    mu_x = mu_x0 - k_x * (Fz - Fz0);
    mu_x = max(mu_x, 0.90);

    % Lateral force — simplified Pacejka (E = 0)
    %   Fy = D * sin(C * atan(B * alpha))
    %   BCD = Ca  (cornering stiffness)

    % Peak value with camber penalty
    D = mu_y * Fz * (1 - k_gamma * IA^2);
    D = max(D, 1);      % prevent divide-by-zero in B at near-zero Fz

    % Load-proportional cornering stiffness
    Ca = Ca0 * (Fz / Fz0);
    B = Ca / (C * D);
    Fy_slip = D * sin(C * atan(B * alpha));
    Fy_camber = Cgamma * IA;
    Fy = Fy_slip + Fy_camber;
    Fx_max = mu_x * Fz;
    lateral_demand = (Fy_slip / D)^2;
    Fx = Fx_max * sqrt(max(1 - lateral_demand, 0));

end
