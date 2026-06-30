function car = makeCar2(mass, h_cg, tw, wb, wdf, lltd, cla, cda, cop, torque_file, finalGear, powerMultiplier, rs, iag)

    arguments
        mass = 268;
        h_cg = 0.303;
        tw = 1.245;
        wb = 1.53;
        wdf = 0.5;
        lltd = 0.5;
        cla = 2.7;
        cda = 1;
        cop = 0.5;
        torque_file = "";
        finalGear = 40/11;
        powerMultiplier = 1;
        rs = 40000;
        iag = 0;
    end

    if torque_file == ""
        torque_file = fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'powertrain', 'torque_curve.xlsx');
    elseif ~isfile(torque_file)
        torque_file = fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'powertrain', torque_file);
    end

    car = struct;
    car.m = mass;
    car.cg = h_cg;

    % Tire model
    car.tire = @tire;
    car.tireRadius = 0.2032; % m
    
    % Suspension model
    sus = struct;
    sus.tw = tw;
    sus.wb = wb;
    sus.wdf = wdf;
    sus.LLTD = lltd;
    sus.rgf = rs;
    sus.pg = 0;
    sus.iag = iag;
    car.sus = sus;

    % Aero model
    aero = struct;
    aero.ClA = cla;
    aero.CdA = cda;
    aero.CoP = cop;
    car.aero = aero;

    % Powertrain model
    pwr = struct;
    torque_points = readmatrix(torque_file);
    rpm = torque_points(:,1);
    Nm = torque_points(:,2) * powerMultiplier;
    pwr.torque = spline(rpm, Nm);  % spline() is built-in; csaps() requires Curve Fitting Toolbox
    pwr.primaryGear = 19/9;
    pwr.finalGear = finalGear;
%     pwr.gears = 29/18; % 3rd only
    pwr.gears = [2.66666667, 1.9375, 1.611111111, 1.409090909, 1.260869565, 1.166666667]; % 1-6
    pwr.redline = 13500;
    pwr.drivetrainEff = 0.90; % chain/primary/final drive losses
    pwr.brakeBias = 0.70; % fraction of braking force to front axle
    pwr.maxVel = pwr.redline * (2*pi*car.tireRadius) / (60 * pwr.primaryGear * pwr.finalGear * pwr.gears(end));
%     Vs = zeros(length(rpm), 1);
%     torque1 = 0;
%     figure
%     hold on
%     for i = 1:length(pwr.gears)
%         gear_ratio = pwr.primaryGear * pwr.finalGear * pwr.gears(i);
%         Vs = rpm / 60 / gear_ratio * (2*pi*car.tireRadius);
%         torque1 = Nm * gear_ratio; % this run was 4th gear
%         Ax = torque1 / car.tireRadius / car.m;
%         fnplt(csaps(Vs, Ax))
%     end
    % From input model generate t_max vs v plot
%     Vs = 3:3:36;
%     m_torque = zeros(length(Vs), 1);
%     for i = 1:length(pwr.gears)
%         for j = 1:length(Vs)
%             m_torque(j) = max(m_torque(j), )

    car.pwr = pwr;
end