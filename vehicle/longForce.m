function [Ax, P_eng] = longForce(Axg, car, V, dir)
    % Load car variables
    W = car.m * 9.81; % N
    cg = car.cg; % m
    tw = car.sus.tw; % m
    ClA = car.aero.ClA; % m^2
    CdA = car.aero.CdA; % m^2
    wb = car.sus.wb; % m
    wdf = car.sus.wdf; % 0-1, % front
    CoP = car.aero.CoP; % 0-1, % front
    pg = car.sus.pg; % pitch stiffness, deg/g
    
    % Find wheel loads
    Fz = loadTransfer(car, 0, Axg, V);

    % Find pitch (theta)
    theta = 0 * pg * Axg;
%     IA = car.sus.IA(0, 0, 0, theta); % 0 steer, 0 phif/r, roll
    IA = zeros(2);
    alpha = zeros(2);

    % Traction limit
    Fx = zeros(2);
    for tire = 1:4
        [~, Fx(tire)] = car.tire(Fz(tire), IA(tire), alpha(tire)); % N
    end

    if dir == -1 % braking
        % Fixed front/rear brake proportioning: whichever axle hits its
        % tire limit first under that split caps total braking force.
        brakeBias = car.pwr.brakeBias; % 0-1, % front
        Fx_front_limit = sum(Fx(1,:));
        Fx_rear_limit = sum(Fx(2,:));
        Fx_total = min(Fx_front_limit/brakeBias, Fx_rear_limit/(1-brakeBias));
        Ax = -1 * Fx_total / car.m; % m/s2
        P_eng = 0;
        return
    else % accel
        Fx = sum(Fx(2,:));
    end
    
    % accel
    maxVel = car.pwr.redline * (2*pi*car.tireRadius) / (60 * car.pwr.primaryGear * car.pwr.finalGear * car.pwr.gears(end));
    % power limit
    for i = 1:length(car.pwr.gears)
        gear = i;
        gear_ratio = car.pwr.primaryGear * car.pwr.finalGear * car.pwr.gears(i);
        revs = 60 * gear_ratio * V / (2*pi*car.tireRadius);
        if revs < car.pwr.redline
            break
        end
    end
    if gear == 1
        revs = max(8000, revs); % clutch slipping
    end
    Nm = ppval(car.pwr.torque, revs) * car.pwr.gears(gear) * car.pwr.finalGear * car.pwr.primaryGear * car.pwr.drivetrainEff; % run from 4th gear
    Fx_eng = Nm / car.tireRadius;
    Fx_eng = Fx_eng - (0.5 * 1.225 * CdA * V^2); % drag
    if V > maxVel
        Fx_eng = min(0, Fx_eng);
    end
    Fx = min(Fx, Fx_eng);
    P_eng = ppval(car.pwr.torque, revs) * revs / 9.5488; % Watts
    if Fx_eng > Fx
        P_eng = Fx / Fx_eng;
    end
    Ax = Fx / car.m; %m/s^2
end