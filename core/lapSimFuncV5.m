% BFR lapsim!

function [Total_Points, Endurance_Score, Autocross_Score, ...
    Skidpad_Score, Accel_Score, enduroDat] = lapSimFuncV5(mass, h_cg, tw,...
    wb, wdf, lltd, cla, cda, cop, torque_file, finalGear, powerMultiplier, rollStiff, camberGain)

    car = makeCar2(mass, h_cg, tw, wb, wdf, lltd, cla, cda, cop,...
        torque_file, finalGear, powerMultiplier, rollStiff, camberGain);

    ggv = makeGGVc(car);

    % Load tracks
    data_root = fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'tracks');
    enduro_track = fullfile(data_root, 'michigan_enduro_2025_L6_v1.csv');
    autocross_track = fullfile(data_root, 'autox_2025_r2.csv');
    accel_track = repmat([1, 0], 95, 1);
    skidpad_radius = 15.25/2;
    cone_dist = 0.25; % how far skidpad drivers stay from the cones
    % total radius = skidpad + cone dist + track width + half tire that's
    % outside the track width
    skidpad_curvature = 1 / (skidpad_radius + cone_dist + (car.sus.tw+0.1));
    skidpad_length = 2 * pi / skidpad_curvature;
%     skidpad_segments = 25;
%     skidpad_track = repmat([skidpad_length/skidpad_segments, skidpad_curvature], skidpad_segments, 1);

    % Driver info
    driverConsistencyE = 0.925; % approx from 2025 (all teams)
    driverConsistencyAutoX = 0.95;
    driverConsistencySkidpad = 0.97;
    driverStdDev = 0.06211; % deviation of lap times (all drivers 2025)

    % Endurance Sim
    [enduro_lapTime, enduroDat] = lap(car, ggv, enduro_track);
    enduro_time = 10*enduro_lapTime / driverConsistencyE;
    enduro_tmin = min(1295.297, enduro_time); % 2025 winner
    enduro_tmax = enduro_tmin * 1.45;
    Endurance_Score = 250 * (enduro_tmax / enduro_time - 1)/(enduro_tmax / enduro_tmin - 1) + 25;

    % Effiency score
    laps = 10; % laptotal = lapyours for this purpose
    eff_fac1 = (enduro_tmin / laps) / (enduro_time / laps);
    CO2min = 0.5534;
    CO2fac = 2.31; % kg/L
    CO2_lap = enduroDat.liters * CO2fac / 10;
    eff_fac2 = CO2min / CO2_lap;
    eff_fac = eff_fac2 * eff_fac1;
    eff_min = (enduro_tmin/enduro_tmax) * (CO2min / (60.06*22/1000)); % idrk what's going on here tbh
    eff_max = 0.815;
    eff_score = 100 * (eff_fac - eff_min) / (eff_max  - eff_min);
    Endurance_Score = Endurance_Score + eff_score;

    % Load real data for comparison
    enduro_telem = readtable(enduro_track, 'Range', 'A11');
    enduroDat.Vreal = enduro_telem.Speed;
    enduroDat.Xreal = enduro_telem.Distance;
%     enduroDat.ggv = ggv;
%     enduroDat.Ayreal = enduro_telem.IMUAccelsLateralAcceleration / 100 * 9.8; % m/s2
%     enduroDat.Axreal = enduro_telem.IMUAccelsLongitudinalAcceleration / 100 * 9.8;

    % Autocross sim
    [autox_lapTime, ~] = lap(car, ggv, autocross_track, 0, 53.040); % Ideal time
    % Max score est for normal dist
    autox_time = (autox_lapTime/driverConsistencyAutoX) - driverStdDev * sqrt(2*log(4));
    autox_tmin = min(48.878, autox_time);
    autox_tmax = autox_tmin * 1.45;
    Autocross_Score = 118.5 * (autox_tmax / autox_time - 1)/(autox_tmax / autox_tmin - 1) + 6.5;

    % Accel sim
    [accel_time, ~] = lap(car, ggv, accel_track); % w/ TC/autoshift this is easy to drive
    accel_tmin = min(4.169, accel_time);
    accel_tmax = accel_tmin * 1.50;
    Accel_Score = 95.5 * (accel_tmax / accel_time - 1)/(accel_tmax / accel_tmin - 1) + 4.5;

    % Skidpad sim
%     [skidpad_lapTime, ~] = lap(car, ggv, skidpad_track);
    skidpadVel = fnval(ggv.cornering, skidpad_curvature);
    skidpad_lapTime = skidpad_length / skidpadVel;
    % Max score est from normal dist
    skidpad_time = skidpad_lapTime / driverConsistencySkidpad - driverStdDev * sqrt(2*log(4));
    skidpad_tmin = min(5.080, skidpad_time);
    skidpad_tmax = skidpad_tmin * 1.25;
    Skidpad_Score = 71.5 * ((skidpad_tmax/skidpad_time)^2-1)/((skidpad_tmax/skidpad_tmin)^2-1) + 3.5;
    Total_Points = Endurance_Score + Autocross_Score + Accel_Score + Skidpad_Score;
end