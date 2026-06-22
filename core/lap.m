% rewite to start closed loops @ flying lap

function [lapTime, dat] = lap(car, ggv, track, closed, refLap)
    arguments  
        car = makeCar2();
        ggv = makeGGVc(car);   
        track = 'C:\Users\apple\OneDrive\Documents\MATLAB\lap_sim_backend-main\michigan_enduro_2025_L6_v1.csv';
        closed = 1; % is a closed loop
        refLap = 1; % s, only matters if open loop
    end
%     clc; close all
%     ggv = makeGGVc(car);
    dat = struct;
    if ischar(track)
        [lengths, curvatures, ~] = makeTrackFunc2(track, closed, refLap, car.sus.tw); % defaults to 2025 enduro lap 6
%         dat.X = splined_coords(:,1);
%         dat.Y = splined_coords(:,2);
%         [lengths, curvatures] = get_lengths_and_curvatures(splined_coords, closed);
        % Remove any zero lengths to eliminate errors
        zs = find(lengths ~= 0);
        lengths = lengths(zs);
        curvatures = curvatures(zs);
%         dat.X = dat.X(zs);
%         dat.Y = dat.Y(zs);
%         curvatures = smoothdata(curvatures, 'gaussian', 15); % smooth gps track
    else % track should then be list of lengths and curvatures
        lengths = track(:,1);
        curvatures = track(:,2);
    end



    r_min = 3; % rly should come from car, but physics here are bad
    r_min = r_min-car.sus.tw/2; % m
    c_min = 1 / r_min;
    
    tw_default = 1.245;
    tw_diff = car.sus.tw - tw_default;
    relspd = -0.4 * tw_diff; % fraction less speed (-0.4 [m/s] / [m/s] / m)
    % 0.4 is orig goemetry relspd from last years db

    curvatures = abs(curvatures);
    curvatures = min(curvatures, c_min);

    % Forward sim
    n = length(curvatures);
    Vfs = zeros(n, 1);
    Axfs = zeros(n, 1);
    Ayfs = zeros(n, 1);
    Vfs(1) = 15; % start at 10 m/s - lazy cheat
    for i = 1:n
        V = Vfs(i);
        c = abs(curvatures(i));
        vmax = ppval(ggv.cornering, c); % m/s2
        Ay_max = max(vmax^2 * c, 0.001); % get rid of div/0 err
        if V < vmax % car can accelerate
            Ay = V^2 * c; % m/s2
            Ax_max = ppval(ggv.accel, V); % m/s2
            Ax = sqrt(max(0, Ax_max^2 * (1 - (Ay / Ay_max))));
            Vfs(i+1) = sqrt(max(0, V^2 + 2 * Ax * lengths(i)));
        else
            Vfs(i+1) = vmax;
            Ax = 0;
            Ay = Ay_max;
        end
        Axfs(i) = Ax;
        Ayfs(i) = Ay;
    end
    Vfs = Vfs(2:end);
%     figure
%     hold on
%     plot(Vfs)
%     yyaxis right
%     plot(Ayfs)
%     plot(Axfs)
%     patch(X, Y, Vfs, 'EdgeColor', 'Interp', 'FaceColor', 'none')
%     axis equal

    % Backward sim
    n = length(curvatures);
    Vrs = zeros(n+1, 1);
    Axrs = zeros(n, 1);
    Ayrs = zeros(n, 1);
    Vrs(end) = 10;
    for i = n:-1:1
        V = Vrs(i+1);
%         fprintf('V = %.2f @ step %.0f \n', V, i)
        c = abs(curvatures(i));      
        vmax = ppval(ggv.cornering, c); % m/s
        Ay_max = max(vmax^2 * c, 0.001); % get rid of div/0 err
        % Aymax correction for dynamic wait
        if i > 1
            dAy_max = 1/car.sus.rgf * 20000;
            Ay_prev = Ayrs(i-1);
            Ay_max = min(Ay_max, Ay_prev+dAy_max);
        end
        if V < vmax
            Ay = V^2 * c; % m/s2
            Ax_max = -1*ppval(ggv.deccel, V); % m/s2
            % Bug #7: dAy_max correction (above) can push Ay_max below Ay, producing
            % imaginary sqrt — guard with max(0,...) to keep velocities real.
            Ax = sqrt(max(0, Ax_max^2 * (1 - (Ay / Ay_max))));
            Vrs(i) = sqrt(max(0, V^2 + 2 * Ax * lengths(i)));
        else
            Vrs(i) = vmax;
            Ay = Ay_max;
            Ax = 0;
        end
        Ayrs(i) = Ay;
        Axrs(i) = Ax;
    end
    Vrs = Vrs(1:end-1);

    % Final V is minimum of braking and accel limits
    Vs = min(Vfs, Vrs);

% Tw shit
    Vs = Vs * (1 + relspd);

    braking = Vfs > Vrs;
    accel = Vrs > Vfs;
    Ays = Ayfs .* accel + Ayrs .* braking;
    Axs = Axfs .* accel - Axrs .* braking;
%     plot(Vs)

%     figure
%     patch(X, Y, Vs, 'EdgeColor', 'Interp', 'FaceColor', 'none')
%     axis equal
%     colorbar

    dist = zeros(n, 1);
    time = zeros(n, 1);

    for i = 1:n
        dist(i) = sum(lengths(1:i));
        time(i) = sum(lengths(1:i) ./ Vs(1:i));
    end
    
    lapTime = sum(lengths ./ Vs);
    dat.time = time;
    dat.lapTime = lapTime;
    dat.V = Vs;
    dat.dist = dist;
    dat.Ays = Ays;
    dat.Axs = Axs;
     power = zeros(n, 1); % W
    % Effiiency calcs
    for i = 1:n
        if Axs(i) > 0
            power(i) = ppval(ggv.power, Vs(i)) * Axs(i)/ppval(ggv.accel, Vs(i));
        end
    end
    energy = power .* (lengths ./ Vs);   % J
    total_energy = sum(energy) / 1000; % kJ
    LHV = 30000; % kJ/kg
    eta = 0.3;
    fuel = (total_energy / LHV) / eta; % kg
    fuelLap = fuel / 0.7;
    dat.liters = fuelLap * 10 * 1.5;
end