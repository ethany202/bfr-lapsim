% Yaw Moment Diagram with Beta and Delta Isolines
clear; clc; close all;

% --- Vehicle Parameters ---
m = 1200.0;        % Mass (kg)
g = 9.81;          % Gravity (m/s^2)
L = 2.5;           % Wheelbase (m)
a = 1.1;           % Distance from CG to front axle (m)
b = L - a;         % Distance from CG to rear axle (m)

% Static normal loads
W_f = m * g * (b / L);
W_r = m * g * (a / L);

% --- Tire Parameters ---
mu_y = 1.2;        % Peak lateral friction coefficient (given)
Caf = 60000;       % Front cornering stiffness (N/rad)
Car = 60000;       % Rear cornering stiffness (N/rad)

% --- Sweep Ranges ---
% Defining the grid of sideslip and steering angles
beta_deg = -12:2:12;       % Sideslip angles (\beta) in degrees
delta_deg = -15:3:15;      % Steering angles (\delta) in degrees

beta_rad = deg2rad(beta_deg);
delta_rad = deg2rad(delta_deg);

% Preallocate arrays for the mesh
CY_beta_lines = zeros(length(delta_rad), length(beta_rad));
CN_beta_lines = zeros(length(delta_rad), length(beta_rad));

CY_delta_lines = zeros(length(beta_rad), length(delta_rad));
CN_delta_lines = zeros(length(beta_rad), length(delta_rad));

% --- Tire Force Function ---
% A simple non-linear tire model that smoothly saturates at mu_y * Fz
% Fy = mu * Fz * tanh(Ca * alpha / (mu * Fz))
calc_Fy = @(alpha, Ca, Fz) mu_y * Fz * tanh(Ca * alpha / (mu_y * Fz));

% --- Calculate Isolines (Assuming Yaw Rate r = 0 for standard envelope) ---

% 1. Calculate points for Constant Beta lines (sweeping Delta)
for i = 1:length(beta_rad)
    beta = beta_rad(i);
    for j = 1:length(delta_rad)
        delta = delta_rad(j);
        
        % Slip angles (SAE convention)
        alpha_f = beta - delta; 
        alpha_r = beta;
        
        % Calculate lateral forces (negative slip generates positive opposing force)
        Fy_f = calc_Fy(-alpha_f, Caf, W_f); 
        Fy_r = calc_Fy(-alpha_r, Car, W_r);
        
        % Total force and moment
        Fy_total = Fy_f + Fy_r;
        Mz_total = a * Fy_f - b * Fy_r;
        
        % Convert to Coefficients
        CY_beta_lines(j, i) = Fy_total / (m * g);
        CN_beta_lines(j, i) = Mz_total / (m * g * L);
    end
end

% 2. Calculate points for Constant Delta lines (sweeping Beta)
for j = 1:length(delta_rad)
    delta = delta_rad(j);
    for i = 1:length(beta_rad)
        beta = beta_rad(i);
        
        alpha_f = beta - delta;
        alpha_r = beta;
        
        Fy_f = calc_Fy(-alpha_f, Caf, W_f);
        Fy_r = calc_Fy(-alpha_r, Car, W_r);
        
        Fy_total = Fy_f + Fy_r;
        Mz_total = a * Fy_f - b * Fy_r;
        
        CY_delta_lines(i, j) = Fy_total / (m * g);
        CN_delta_lines(i, j) = Mz_total / (m * g * L);
    end
end

% --- Plotting ---
figure('Position', [100, 100, 850, 650]);
hold on; % grid on;

% Plot Constant Beta Lines (Solid Blue)
for i = 1:length(beta_rad)
    plot(CY_beta_lines(:, i), CN_beta_lines(:, i), 'b-', 'LineWidth', 1.2);
    % Label the ends of the lines
    text(CY_beta_lines(end, i), CN_beta_lines(end, i), sprintf(' \\beta=%.0f^\\circ', beta_deg(i)), ...
        'FontSize', 8, 'Color', 'b', 'VerticalAlignment', 'bottom');
end

% Plot Constant Delta Lines (Dashed Red)
for j = 1:length(delta_rad)
    plot(CY_delta_lines(:, j), CN_delta_lines(:, j), 'r-', 'LineWidth', 1.2);
    % Label the ends of the lines
    text(CY_delta_lines(1, j), CN_delta_lines(1, j), sprintf(' \\delta=%.0f^\\circ', delta_deg(j)), ...
        'FontSize', 8, 'Color', 'r', 'VerticalAlignment', 'bottom');
end

% Center axes
xline(0, 'k-', 'LineWidth', 1, 'HandleVisibility', 'off');
yline(0, 'k-', 'LineWidth', 1, 'HandleVisibility', 'off');

% Formatting
title(sprintf('Yaw Moment Diagram (Isolines of \\beta and \\delta, \\mu_y = %.1f)', mu_y), 'FontSize', 14);
xlabel('Lateral Acceleration Coefficient (C_Y)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Yaw Moment Coefficient (C_N)', 'FontSize', 12, 'FontWeight', 'bold');

% Create dummy plots for a clean legend
plot(NaN, NaN, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Constant \beta (Sideslip)');
plot(NaN, NaN, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Constant \delta (Steer)');
% legend('Location', 'northeast', 'FontSize', 11);

% Set limits based on mu_y
xlim([-mu_y - 0.2, mu_y + 0.2]);
ylim([-0.6, 0.6]);
hold off;