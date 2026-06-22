% TKP Lapsim

% Load car

% Car is composed of five parts
%   Tire - function of alpha, Fz, IA (more?)
%   Sus - wb, tw, camber grad in heave/roll, caster, kpi, stiff, LLTD, wdf
%   Pwr - torque curve, final drive, gear ratios, drivetrain
%   Aero - CLA, CDA, CoP
%   Car - mass, cg, (Izz...?)

% Make GGV

function ggv = makeGGVc(car)
    clc; close all

    % Find lateral grip capacity
    radii = 3:3:30;
    lineLen = 0;
    velocity_y = zeros(length(radii), 1);
    Ays = zeros(length(radii), 1);
    for turn = 1:length(radii)   
        R = radii(turn);
        fprintf(repmat('\b',1,lineLen))
        lineLen = fprintf('Finding max Ay at R = %.0f m \n', R);
                
        % Start with both tires on limit, then adjust alphas until Mz = 0
        af = 12;
        ar = 12;
        sense = 0.005;
        mzs = zeros(50, 1);
        afs = zeros(50, 1);
        ars = zeros(50, 1);
        for i = 1:50
           [AY, Mz] = findAy(R, car, af, ar); % find Ay, Mz with this alp
           mzs(i) = Mz;
           afs(i) = af;
           ars(i) = ar;
           if abs(Mz) < 1
               break
           elseif Mz > 0
               af = af - Mz * sense;
           else
               ar = ar + Mz * sense;
           end
           if i == 50
               fprintf('...Mz did not converge \n')
               figure
               hold on
               yyaxis left
               plot(mzs)
               yyaxis right
               plot(afs)
               plot(ars)
           end
        end
       
        velocity_y(turn) = sqrt(AY * R);
        Ays(turn) = AY;
%         r = abs(AY)/V1;
%         beta = ar + car.b*r/V1;
%         delta = beta+car.a*r/V1 - af;
%         steer(turn) = rad2deg(delta);
        % Check code
%         [Ay, Mz] = corneringForce(AY, R, car, deg2rad(af), deg2rad(ar));
%         fprintf(', Ay_err %.2f, Mz = %.1f \n', abs(AY - Ay), Mz)
    end
    fprintf(repmat('\b',1,lineLen))
    fprintf('Cornering Envelope Complete! \n')
    cornering = spline(radii,velocity_y);
    cornering2 = spline(velocity_y, Ays);
    curvature = 1 ./ radii;
    % Limit Ay to not violate max vel
    curvature = [curvature, 0];
    velocity_y2 = [velocity_y; car.pwr.maxVel];
    cornering3 = spline(curvature, velocity_y2);
    
    % Find accel ability
    vels = 3:3:36;
    Axs = zeros(length(vels), 1);
    Ps = zeros(length(vels), 1);
    for i = 1:length(vels)
        V = vels(i);
        Axg = 1;
        sense = 1;
        for j = 1:50
            [Ax, P_eng] = longForce(Axg, car, V, 1); % 1 = accel
            diff = Ax - Axg;
            if abs(diff) < 0.01
                Axs(i) = Ax;
                Ps(i) = P_eng;
                break
            end
            Axg = Axg + sense * diff;
        end     
    end
    accel = spline(vels, Axs);
    power = spline(vels, Ps);
%     fnplt(accel)
    % Find deccel ability
    vels = 3:3:36;
    Axs = zeros(length(vels), 1);
    for i = 1:length(vels)
        V = vels(i);
        Axg = -1;
        sense = 1;
        for j = 1:50
            [Ax, ~] = longForce(Axg, car, V, -1); % 1 = accel
            diff = Ax - Axg;
            if abs(diff) < 0.01
                Axs(i) = Ax;
                break
            end
            Axg = Axg + sense * diff;
        end     
    end
    deccel = spline(vels, Axs);
%     fnplt(deccel)

    % Plot ggv
%     plotGGV(accel, deccel, cornering2)
    ggv = struct;
    ggv.accel = accel;
    ggv.deccel = deccel;
    ggv.cornering = cornering3;
    ggv.corneringAy = cornering2;
    ggv.power = power;
    plotGGV(accel, deccel, cornering2)
end


%% Functions

function [Ay, Mz] = findAy(R, car, af, ar)
    Ayg = 1;
    sense = 1;
    Aygs = zeros(50, 1);
    for i = 1:50
        [Ay, Mz] = corneringForce(Ayg, R, car, deg2rad(af), deg2rad(ar));
        diff = Ay - Ayg;
        if abs(diff) < 0.01
            return
        end
        Ayg = Ayg + sense*diff;
        Aygs(i) = Ayg;
    end
    plot(Aygs)
end

function plotGGV(accel, deccel, cornering2)
    % 1. Define your evaluation grid
    v_min = 0;   
    v_max = 35; % Replace with your actual max velocity
    num_v = 50;  % Resolution for velocity
    num_theta = 50; % Resolution for the ellipse 
    
    v_vec = linspace(v_min, v_max, num_v);
    theta_vec = linspace(0, 2*pi, num_theta);
    
    [V_grid, Theta_grid] = meshgrid(v_vec, theta_vec);
    
    % 2. Evaluate the csaps splines over the velocity grid
    % Using fnval to get values from the csaps structures
    ax_acc_val = ppval(accel, V_grid);
    ax_dec_val = ppval(deccel, V_grid); 
    ay_val = ppval(cornering2, V_grid);
    
    % 3. Calculate Ay (Lateral)
    % Assuming cornering limit is symmetric left and right
    Ay = ay_val .* sin(Theta_grid);
    
    % 4. Calculate Ax (Longitudinal)
    Ax = zeros(size(V_grid));
    
    % Create masks for the accelerating (front) and braking (rear) halves
    is_accel = cos(Theta_grid) >= 0;
    is_deccel = cos(Theta_grid) < 0;
    
    % Apply accel limits where cos(theta) is positive
    Ax(is_accel) = ax_acc_val(is_accel) .* cos(Theta_grid(is_accel));
    
    % Apply deccel limits where cos(theta) is negative
    % Note: Using abs() to ensure it works whether your deccel spline outputs positive magnitudes or negative values. 
    % The cos() term will naturally make the final Ax negative.
    Ax(is_deccel) = abs(ax_dec_val(is_deccel)) .* cos(Theta_grid(is_deccel));
    
    % 5. Create the Surface Plot
    figure('Name', 'GGV Diagram', 'Color', 'w');
    surf(Ay, Ax, V_grid, 'EdgeColor', 'none', 'FaceAlpha', 0.85);
    
    % Formatting for better visualization
    colormap jet;       % Color maps nicely to velocity or height
    colorbar;
    camlight left;      % Adds some shading to make the 3D shape pop
    lighting gouraud;
    
    xlabel('Lateral Accel - Ay (m/s2)');
    ylabel('Longitudinal Accel - Ax (m/s2)');
    zlabel('Velocity - V');
    title('GGV Performance Envelope');
    grid on;
    zlim([0 28])
%     axis equal; % Keeps the G-circle from stretching into an oval visually
    xlim([-25 25])
    ylim([-25 25])
    view(45, 30);
end
