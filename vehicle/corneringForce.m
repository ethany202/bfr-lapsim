function [Ay, Mz] = corneringForce(Ayg, R, car, af, ar)
    % Find forces from inputs [m/s2, m, struct, rad, rad]

    % Load car variables
    W = car.m * 9.81; % N
    cg = car.cg; % m
    tw = car.sus.tw; % m
    ClA = car.aero.ClA; % m^2
    wb = car.sus.wb; % m
    wdf = car.sus.wdf; % 0-1, % front
    CoP = car.aero.CoP; % 0-1, % front
    LLTD = car.sus.LLTD; % 0-1, % front
    rgf = car.sus.rgf; % rad/g front
    rgr = (1-LLTD) / LLTD * rgf; % rad/g rear

    % Find wheel loads
    V = sqrt(Ayg * R); % m/s
    Fz = loadTransfer(car, Ayg, 0, V);

    % Find delta, beta
    b = wb * wdf; % m
    a = wb - b; % m
    r = abs(Ayg)/V; % 1/s
    beta = ar + b*r/V; % Rad
    delta = beta+a*r/V - af; % Rad

    % Find pitch and roll (make later)
    phif = 0;
    phir = 0;

    % find IAs
%     IA_fo = car.sus.camberF(delta, phif); % rad
%     IA_fi = car.sus.camberF(-delta, -phif); % rad
%     IA_ro = car.sus.camberR(delta, phif); % rad
%     IA_ri = car.sus.camberR(-delta, -phif); % rad
%     IA = [IA_fo, IA_fi; IA_ro; IA_ri]; % rad
    IA = [0 0; 0 0];

    % set alphas
    alpha = [af, af; ar, ar]; % rad

    % Now use tire model to find fy
    Fy = zeros(2); % N
    for tire = 1:4
        [Fy(tire), ~] = car.tire(Fz(tire), IA(tire), alpha(tire)); % N
    end

    % Adjustment
    adj = 1 - (car.sus.rgf/40000/50);

    Ay = adj * sum(Fy(:)) / car.m; % m/s2
    Mz = a * (Fy(1)+Fy(3)) - b * (Fy(2) + Fy(4)); % Nm (OS > 0, US < 0)
end