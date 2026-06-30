function Fz = loadTransfer(car, Ay, Ax, V)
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

    % Find downforce
    DF = ClA * 1.225 * 0.5 * V^2; % N
    % Split each axle's downforce share across its two wheels (was double-counted)
    DFz = [DF*CoP/2, DF*CoP/2; DF*(1-CoP)/2, DF*(1-CoP)/2];

    % Find wheel loads
    % Lateral load transfer
    dWy = Ay * car.m * cg / tw; % N
    dWyF = dWy * LLTD; % N
    dWyR = dWy - dWyF; % N

    % Longitudinal load transfer
    dWx = Ax * car.m * cg / wb; % Ax > 0 if accel fwd

    Fz = [W/2*wdf + dWyF - dWx, W/2*wdf - dWyF - dWx;
        W/2*(1-wdf) + dWyR + dWx, W/2*(1-wdf) - dWyR + dWx] + DFz;
end