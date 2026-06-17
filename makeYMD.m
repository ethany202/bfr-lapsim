% TKP Lapsim

% Load car

% Car is composed of five parts
%   Tire - function of alpha, Fz, IA (more?)
%   Sus - wb, tw, camber grad in heave/roll, caster, kpi, stiff, LLTD, wdf
%   Pwr - torque curve, final drive, gear ratios, drivetrain
%   Aero - CLA, CDA, CoP
%   Car - mass, cg, (Izz...?)

% Make GGV

function makeYMD(car)

    % Load car variables
    wb = car.sus.wb; % m
    wdf = car.sus.wdf; % 0-1, % front
    clc; close all
    betas = -12:1:12;
    for j = 1:length(betas)
        beta = betas(j);
        deltas = -12:1:12;
        % Find lateral grip capacity
        radius = 12; % m
        V = 14; % m/s
        Ays = zeros(length(deltas), length(betas));
        Mzs = zeros(length(deltas), length(betas));
        for i = 1:length(deltas)
            delta = deltas(i);
            R = radius;

            % Find slip angles from inputs
            b = wb * wdf; % m
            a = wb - b; % m
            r = 0; %abs(Ayg)/V; % 1/s
            af = beta+delta;
            ar = beta;
            fprintf('af: %.0f, ar: %.0f \n', af, ar)
            [AY, Mz] = findAy(V, car, af, ar); % find Ay, Mz with this alp
              
    %         velocity_y(turn) = sqrt(AY * R);
            
            Ays(i, j) = AY;
            Mzs(i, j) = Mz;
    %         r = abs(AY)/V1;
    %         beta = ar + car.b*r/V1;
    %         delta = beta+car.a*r/V1 - af;
    %         steer(turn) = rad2deg(delta);
            % Check code
    %         [Ay, Mz] = corneringForce(AY, R, car, deg2rad(af), deg2rad(ar));
    %         fprintf(', Ay_err %.2f, Mz = %.1f \n', abs(AY - Ay), Mz)
        end
    fprintf('Delta sweep @ beta = %.1f complete! \n', beta)
    end
    
    figure
    hold on
    for i = 1:length(betas)
        plot(Ays(:,i), Mzs(:,i))
    end
    
   

   
end


%% Functions

function [Ay, Mz] = findAy(V, car, af, ar)
    Ayg = 1;
    sense = 1;
    Aygs = zeros(50, 1);
    for i = 1:50
        [Ay, Mz] = corneringForceV(Ayg, V, car, deg2rad(af), deg2rad(ar));
        diff = Ay - Ayg;
        if abs(diff) < 0.01
            return
        end
        Ayg = Ayg + sense*diff;
        Aygs(i) = Ayg;
    end
    plot(Aygs)
end

