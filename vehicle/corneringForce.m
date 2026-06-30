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

    % Find roll angle from lateral load transfer (chassis treated as rigid in roll)
    phi = Ayg * car.m * cg / (rgf + rgr); % rad

    % find IAs - camber gain (iag) converts roll angle into camber loss at
    % the outer (load-dominant) tire; inner tire stays near its static
    % setting since it carries little load and barely affects total Fy
    IA_fo = -car.sus.iag * phi; % rad
    IA_ro = -car.sus.iag * phi; % rad
    IA = [IA_fo, 0; IA_ro, 0]; % rad

    % set alphas - outer/inner tires see different slip angle because the
    % track-width offset from the yaw center adds/subtracts tw/(2*R)
    dAlpha = tw / (2*R); % rad
    alpha = [af - dAlpha, af + dAlpha; ar - dAlpha, ar + dAlpha]; % rad

    % Now use tire model to find fy
    Fy = zeros(2); % N
    for tire = 1:4
        [Fy(tire), ~] = car.tire(Fz(tire), IA(tire), alpha(tire)); % N
    end

    Ay = sum(Fy(:)) / car.m; % m/s2
    Mz = a * (Fy(1)+Fy(3)) - b * (Fy(2) + Fy(4)); % Nm (OS > 0, US < 0)
end