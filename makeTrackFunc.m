function [splined_coords, dat] = makeTrackFunc(filename, closed, laptime, tw)

% --- 1. Load the Data ---
% Replace 'telemetry_data.csv' with your actual file name
arguments
    filename = 'enduro_2026_lap6v4.csv';
    closed = 1; % closed loop
    laptime = 1000; % s, this is an obviously wrong value intentionally
    tw = 1.245; % BFR 2025 car
end

id = 'MATLAB:table:ModifiedAndSavedVarnames';
warning('off',id)
data = readtable(filename);
warning('on',id)

% Extract columns based on your specific names
% (Ensure these string names perfectly match your CSV headers)
time = data.Time;
lat_accel = data.IMUAccelsLateralAcceleration;     % in centig
lon_accel = data.IMUAccelsLongitudinalAcceleration; % in centig
gps_lon = data.GPSLongitude; % in degrees
gps_lat = data.GPSLatitude;  % in degrees
yaw_rate_full = data.IMUAccelsYawRate; % in rad/s

% --- 2. Convert GPS (Degrees) to Local Cartesian (Meters) ---
% We use the equirectangular approximation which is highly accurate for track-scale distances
R_earth = 6371000; % Radius of Earth in meters

% Reference point (first coordinate)
lat0 = gps_lat(1);
lon0 = gps_lon(1);

% Convert to X (East) and Y (North) in meters
X_m = (gps_lon - lon0) .* cosd(lat0) .* (pi / 180) .* R_earth;
Y_m = (gps_lat - lat0) .* (pi / 180) .* R_earth;

if closed == 1
    % --- 3. Find the Lap (Crossover Point) ---
    num_points = length(time);
    lap_start_idx = -1;
    lap_end_idx = -1;
    
    % Parameters for lap finding
    % Minimum time for a lap (prevents matching with the immediate next point)
    min_lap_time_seconds = 20; 
    % Distance threshold (meters) to consider the car "at the same spot"
    proximity_threshold_meters = 5.0; 
    
    % Estimate sampling rate to convert min lap time to index distance
    dt = mean(diff(time)); 
    min_idx_gap = round(min_lap_time_seconds / dt);
    
    % Loop through the data to find the first point that gets revisited
    for i = 1:(num_points - min_idx_gap)
        
        % Get the current reference point
        current_pt = [X_m(i), Y_m(i)];
        
        % Look at all points at least 'min_lap_time' in the future
        future_indices = (i + min_idx_gap):num_points;
        future_pts = [X_m(future_indices), Y_m(future_indices)];
        
        % Calculate distances from current point to all future points
        % (vecnorm works on R2017b and newer)
        distances = vecnorm(future_pts - current_pt, 2, 2);
        
        % Find the minimum distance in that future window
        [min_dist, closest_future_idx_offset] = min(distances);
        
        % If the car gets within our threshold, we found our lap!
        if min_dist < proximity_threshold_meters
            lap_start_idx = i;
            % The actual index in the main array
            lap_end_idx = i + min_idx_gap + closest_future_idx_offset - 1; 
            break;
        end
    end
    
    if lap_start_idx == -1
        error('Could not find a closed lap! Try increasing the proximity_threshold_meters.');
    end
    
    fprintf('Lap found!\nStart Index: %d (Time: %.2fs)\nEnd Index: %d (Time: %.2fs)\n', ...
        lap_start_idx, time(lap_start_idx), lap_end_idx, time(lap_end_idx));
else % open lap (i.e. autocross)
    lap_start_idx = 1;
    lap_end_idx = find(time >= laptime, 1);
    if isempty(lap_end_idx)
        lap_end_idx = length(time);
    end
end


% --- 4. Extract the Lap Data ---
lap_time  = time(lap_start_idx:lap_end_idx);
lap_X     = X_m(lap_start_idx:lap_end_idx);
lap_Y     = Y_m(lap_start_idx:lap_end_idx);
lap_acc_X = lon_accel(lap_start_idx:lap_end_idx);
lap_acc_Y = lat_accel(lap_start_idx:lap_end_idx);
lap_yaw_rate = yaw_rate_full(lap_start_idx:lap_end_idx);

% Make dat output real data
dat.lapX = lap_X;
dat.lapY = lap_Y;
dat.Vreal = data.EngineSpeed(lap_start_idx:lap_end_idx) ./ 582; % specifically for BFR25 in 3rd gear

% --- 5. Apply Loop Closure (Distribute the Error) ---
% Even though they are close, lap_X(end) and lap_X(1) are not exactly identical.
% We calculate the exact difference and fade it out linearly across the lap.

err_X = lap_X(end) - lap_X(1);
err_Y = lap_Y(end) - lap_Y(1);

num_lap_points = length(lap_X);

% Create a linear distribution from 0 to 1
correction_weights = linspace(0, 1, num_lap_points)';

% Apply the correction to pull the end point perfectly to the start point
closed_X = lap_X - (err_X .* correction_weights);
closed_Y = lap_Y - (err_Y .* correction_weights);

% Verify perfect closure:
% fprintf('Start Point: (%.2f, %.2f)\n', closed_X(1), closed_Y(1));
% fprintf('End Point:   (%.2f, %.2f)\n', closed_X(end), closed_Y(end));

% --- 6. Plot the Result ---
% figure;
% hold on; grid on; axis equal;
% plot(X_m, Y_m, 'k--', 'LineWidth', 1, 'DisplayName', 'Raw GPS (All Data)');
% plot(closed_X, closed_Y, 'b-', 'LineWidth', 2, 'DisplayName', 'Extracted & Closed Lap');
% scatter(closed_X(1), closed_Y(1), 100, 'g', 'filled', 'DisplayName', 'Start/Finish');
% xlabel('X (meters)');
% ylabel('Y (meters)');
% title('Track Map with Loop Closure');
% legend('Location', 'best');

%% EKF

% --- 1. Setup Data for EKF ---
% Scrub all NaNs from the data arrays by holding the previous valid value
lap_acc_X = fillmissing(lap_acc_X, 'previous');
lap_yaw_rate = fillmissing(lap_yaw_rate, 'previous');
lap_X = fillmissing(lap_X, 'previous');
lap_Y = fillmissing(lap_Y, 'previous');
lap_time = fillmissing(lap_time, 'previous');

% Convert longitudinal acceleration to m/s^2
acc_lon_ms2 = lap_acc_X * 0.0981; 

N = length(lap_time);

% Protect against duplicate timestamps causing dt = 0
time_diffs = diff(lap_time);
time_diffs(time_diffs <= 0) = 0.01; % Force a minimum time step of 10ms
dt = mean(time_diffs);

% --- 2. Initialize EKF Matrices ---
% State vector x = [X; Y; Velocity; Heading_Angle]
x_est = zeros(4, N);

% Initial guesses
x_est(1, 1) = lap_X(1);
x_est(2, 1) = lap_Y(1);
% Guess initial velocity 
x_est(3, 1) = norm([lap_X(5)-lap_X(1), lap_Y(5)-lap_Y(1)]) / (lap_time(5)-lap_time(1)); 
% Guess initial heading
x_est(4, 1) = atan2(lap_Y(5)-lap_Y(1), lap_X(5)-lap_X(1));

% Covariance Matrix P (Uncertainty)
P = eye(4) * 10; 

% Process Noise Q (Trust in the IMU: lower = more trust)
Q = 0.01*diag([0.1, 0.1, 0.5, 0.01]); % Lowered heading noise since yaw rate is highly accurate

% Measurement Noise R (Trust in the GPS: lower = more trust)
R_gps = 10*diag([2.0, 2.0]); 

% --- 3. The EKF Loop ---
for k = 1:(N-1)
    % Current states
    X_k   = x_est(1, k);
    Y_k   = x_est(2, k);
    V_k   = x_est(3, k);
    psi_k = x_est(4, k);
    
    % --- PREDICTION STEP (Using IMU) ---
    % Predict next state based on kinematics
    X_pred   = X_k + V_k * cos(psi_k) * dt;
    Y_pred   = Y_k + V_k * sin(psi_k) * dt;
    V_pred   = V_k + acc_lon_ms2(k) * dt;
    psi_pred = psi_k + lap_yaw_rate(k) * dt; % <-- Beautifully simple now!
    
    x_pred = [X_pred; Y_pred; V_pred; psi_pred];
    
    % Calculate Jacobian F (Much more stable!)
    F = [1, 0,  cos(psi_k)*dt, -V_k*sin(psi_k)*dt;
         0, 1,  sin(psi_k)*dt,  V_k*cos(psi_k)*dt;
         0, 0,  1,              0;
         0, 0,  0,              1];
         
    % Predict Covariance
    P_pred = F * P * F' + Q;
    
    % --- UPDATE STEP (Using GPS) ---
    H = [1, 0, 0, 0;
         0, 1, 0, 0];
         
    % Measurement residual
    z = [lap_X(k+1); lap_Y(k+1)];
    y_res = z - H * x_pred;
    
    % Calculate Kalman Gain
    S = H * P_pred * H' + R_gps;
    K = P_pred * H' / S;
    
    % Final updated state and covariance
    x_est(:, k+1) = x_pred + K * y_res;
    P = (eye(4) - K * H) * P_pred;
end

% Extract smoothed coordinates
fused_X = x_est(1, :)';
fused_Y = x_est(2, :)';

% --- 4. Plot to Compare ---
% figure;
% hold on; grid on; axis equal;
% plot(lap_X, lap_Y, 'r--', 'LineWidth', 1, 'DisplayName', 'Raw GPS Lap');
% plot(fused_X, fused_Y, 'b-', 'LineWidth', 2, 'DisplayName', 'EKF Fused Track');
% xlabel('X (meters)');
% ylabel('Y (meters)');
% title('Raw GPS vs. EKF Fused Trajectory (with Yaw Rate)');
% legend('Location', 'best');

%% --- 5. Spatial Resampling and Splining ---

% 1. Calculate cumulative distance along the fused track
diffs = diff([fused_X, fused_Y]);
segment_lengths = vecnorm(diffs, 2, 2);
dist = [0; cumsum(segment_lengths)]; % Array of distance traveled at each point

% 2. Remove duplicate distances (prevents errors if the car was ever fully stopped)
[unique_dist, unique_idx] = unique(dist);
unique_X = fused_X(unique_idx);
unique_Y = fused_Y(unique_idx);

% 3. Define your new spacing (2 to 5 meters is usually perfect for lapsims)
resample_interval = 2.0; % meters
even_dist = (0:resample_interval:unique_dist(end))';

% 4. Fit a cubic spline and extract evenly spaced coordinates
% The 'spline' method ensures the 1st and 2nd derivatives are continuous,
% which is absolutely mathematically required for smooth curvature!

% splined_X = interp1(unique_dist, unique_X, even_dist, 'spline');
% splined_Y = interp1(unique_dist, unique_Y, even_dist, 'spline');

% The 'p' parameter controls smoothness. 
% p = 1 is exact interpolation (noisy). p = 0 is a perfectly straight line.
% A value near 0.01 to 0.5 usually works magic for track coordinates.
smoothing_factor = 0.3; 

splined_X = csaps(unique_dist, unique_X, smoothing_factor, even_dist);
splined_Y = csaps(unique_dist, unique_Y, smoothing_factor, even_dist);

% Combine them into the Nx2 matrix your function expects
% splined_coords = [splined_X, splined_Y];

% --- Plot to verify ---
% figure;
% hold on; axis equal; grid on;
% plot(fused_X, fused_Y, 'Color', [0.8 0.8 0.8], 'LineWidth', 1, 'DisplayName', 'Dense EKF Track');
% scatter(splined_X, splined_Y, 15, 'b', 'filled', 'DisplayName', 'Splined 2m Nodes');
% title('Track Resampled to 2-Meter Intervals');
% legend('Location', 'best');


%%

% --- Physically Motivated Racing Line (Elastic Band) ---
% Run this AFTER your EKF has generated 'fused_X' and 'fused_Y'

% 1. Setup Parameters
% max_deviation = 2.5; % The distance (in meters) the car can stray from the EKF line
% num_iterations = 500; % How many times we "pull the string tight"
% tension = 0.5; % How aggressively the string pulls (0 to 1)

% --- Physically Motivated Asymmetric Racing Line ---
% Make sure you are using splined_X and splined_Y!
N = length(splined_X);
opt_X = splined_X;
opt_Y = splined_Y;

num_iterations = 2000;
tension = 0.5; 

% --- Vehicle Packaging Parameters ---
% How much wider is the NEW car compared to the original car?
extra_track_width_total = (tw - 1.245); % e.g., 0.3 meters (30cm) wider overall
extra_width_per_side = extra_track_width_total / 2.0;

% Original base boundaries
base_pull_inside = -0.2;  
base_pull_outside = 4.0; 

% Adjusted boundaries for the wider car
% Subtracting the extra width shrinks the corridor.
% If max_pull_inside becomes negative, it forces the centerline outward!
max_pull_inside = base_pull_inside - extra_width_per_side;  
max_pull_outside = base_pull_outside - extra_width_per_side; 

turn_threshold = 0.05; % Deadband for straights

% % Define our Asymmetric rules
% max_pull_inside = 0.2;  % Barely allow it to move inside the driven line (just for smoothing)
% max_pull_outside = 4.0; % Allow it to track way out on corner exits

for iter = 1:num_iterations
    new_X = opt_X;
    new_Y = opt_Y;
    
    for i = 1:N
        % Wrap-around logic
%         idx_prev = ifelse(i == 1, N - 1, i - 1);
%         idx_next = ifelse(i == N, 2, i + 1);
        % Use central difference for smoother normals, handling wrap-around safely
            if i == 1
                idx_prev = N - 1;
            else
                idx_prev = i - 1;
            end
            
            if i == N
                idx_next = 2;
            else
                idx_next = i + 1;
            end
        
        % 1. Target Position (Minimizing Curvature)
        target_X = (opt_X(idx_prev) + opt_X(idx_next)) / 2.0;
        target_Y = (opt_Y(idx_prev) + opt_Y(idx_next)) / 2.0;
        
        proposed_X = opt_X(i) + tension * (target_X - opt_X(i));
        proposed_Y = opt_Y(i) + tension * (target_Y - opt_Y(i));
        
        % 2. Calculate Tangent and Normal of the CURRENT driven line
        dx_fwd = splined_X(idx_next) - splined_X(idx_prev);
        dy_fwd = splined_Y(idx_next) - splined_Y(idx_prev);
        
        len = sqrt(dx_fwd^2 + dy_fwd^2);
        if len == 0, len = 1; end
        
        tx = dx_fwd / len;
        ty = dy_fwd / len;
        
        % Normal pointing "Left" of the driver
        nx = -ty;
        ny = tx;
        
        % 3. Calculate how far and in what direction the point is trying to move
        move_x = proposed_X - splined_X(i);
        move_y = proposed_Y - splined_Y(i);
        
        % Dot product tells us if the movement is to the left (+ value) or right (- value) of the car
        lateral_movement = move_x * nx + move_y * ny;
        
        % 4. Determine if we are turning Left or Right
        % We can use the cross product of sequential vectors to find turn direction
        dx1 = splined_X(i) - splined_X(idx_prev);
        dy1 = splined_Y(i) - splined_Y(idx_prev);
        cross_prod = dx1 * dy_fwd - dy1 * dx_fwd; % + is left turn, - is right turn
        
       % 5. Apply the Asymmetric Constraint WITH DEADBAND!
        if cross_prod > turn_threshold % Firmly Turning LEFT
            if lateral_movement > max_pull_inside % Hitting the left apex brick wall
                lateral_movement = max_pull_inside;
            elseif lateral_movement < -max_pull_outside % Swinging wide right
                lateral_movement = -max_pull_outside;
            end
            
        elseif cross_prod < -turn_threshold % Firmly Turning RIGHT
            if lateral_movement < -max_pull_inside % Hitting the right apex brick wall
                lateral_movement = -max_pull_inside;
            elseif lateral_movement > max_pull_outside % Swinging wide left
                lateral_movement = max_pull_outside;
            end
            
        else % STRAIGHTAWAY (Deadzone)
            % On a straight, there is no "inside" apex. 
            % The string can freely pull up to the outside walls in either direction!
            if lateral_movement > max_pull_outside
                lateral_movement = max_pull_outside;
            elseif lateral_movement < -max_pull_outside
                lateral_movement = -max_pull_outside;
            end
        end
        
        % Reconstruct the proposed point using the constrained lateral movement
        new_X(i) = splined_X(i) + nx * lateral_movement;
        new_Y(i) = splined_Y(i) + ny * lateral_movement;
    end
    
    opt_X = new_X;
    opt_Y = new_Y;
    
    % Force perfect closure
    opt_X(end) = opt_X(1);
    opt_Y(end) = opt_Y(1);
end

% --- 3. Plot the Result ---
% figure;
% hold on; grid on; axis equal;
% 
% % Plot the "Track Boundaries" using a scatter to show the corridor
% scatter(splined_X, splined_Y, 1, 'MarkerEdgeColor', [0.8 0.8 0.8]); 
% % (For a true visual, you could plot +/- normals here, but this keeps it simple)
% 
% plot(splined_X, splined_Y, 'k--', 'LineWidth', 1, 'DisplayName', 'Original EKF (Centerline)');
% plot(opt_X, opt_Y, 'r-', 'LineWidth', 2, 'DisplayName', 'Elastic Racing Line');
% xlabel('X (meters)');
% ylabel('Y (meters)');
% title(sprintf('Physically Optimized Line (Max Deviation: %.1fm)', max_deviation));
% legend('Location', 'best');

%%
% % --- Calculate Track Boundaries (Normals) ---
% left_X = zeros(N, 1);
% left_Y = zeros(N, 1);
% right_X = zeros(N, 1);
% right_Y = zeros(N, 1);
% 
% for i = 1:N
%     % Use central difference for smoother normals, handling wrap-around safely
%     if i == 1
%         idx_prev = N - 1;
%     else
%         idx_prev = i - 1;
%     end
%     
%     if i == N
%         idx_next = 2;
%     else
%         idx_next = i + 1;
%     end
%     
%     % 1. Calculate the Tangent Vector (forward direction)
%     dx = splined_X(idx_next) - splined_X(idx_prev);
%     dy = splined_Y(idx_next) - splined_Y(idx_prev);
%     
%     % Normalize the vector so it has a length of 1
%     len = sqrt(dx^2 + dy^2);
%     if len == 0
%         len = 1; % Prevent division by zero
%     end
%     tx = dx / len;
%     ty = dy / len;
%     
%     % 2. Calculate the Normal Vector (perpendicular direction)
%     % A 90-degree rotation is simply swapping x and y, and negating one
%     nx = -ty;
%     ny = tx;
%     
%     % 3. Project out to the left and right by max_deviation
%     left_X(i) = splined_X(i) + nx * max_deviation;
%     left_Y(i) = splined_Y(i) + ny * max_deviation;
%     
%     right_X(i) = splined_X(i) - nx * max_deviation;
%     right_Y(i) = splined_Y(i) - ny * max_deviation;
% end
% 
% % --- Plotting the Full Track Map ---
% figure;
% hold on; grid on; axis equal;
% 
% % Plot Track Boundaries (Solid grey lines)
% plot(left_X, left_Y, '-', 'LineWidth', 2, 'Color', [0.4 0.4 0.4], 'DisplayName', 'Track Limits');
% plot(right_X, right_Y, '-', 'LineWidth', 2, 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off'); % Hide 2nd legend entry
% 
% % Plot Centerline (Dashed black line)
% plot(splined_X, splined_Y, 'k--', 'LineWidth', 1, 'DisplayName', 'EKF Centerline');
% 
% % Plot Optimized Racing Line (Thick red line)
% plot(opt_X, opt_Y, 'r-', 'LineWidth', 2, 'DisplayName', 'Optimized Racing Line');
% 
% xlabel('X (meters)');
% ylabel('Y (meters)');
% title(sprintf('Track Corridor and Optimal Path (Total Width: %.1fm)', max_deviation * 2));
% legend('Location', 'best');
% 
splined_coords = [opt_X, opt_Y];

%%
% --- Calculate Asymmetric Track Boundaries ---
% Run this AFTER your asymmetric optimization loop

left_bound_X = zeros(N, 1);
left_bound_Y = zeros(N, 1);
right_bound_X = zeros(N, 1);
right_bound_Y = zeros(N, 1);

% These should match your optimizer parameters exactly
% max_pull_inside = -1;  
% max_pull_outside = 4.0; 
% turn_threshold = 0.05; % Deadband to prevent jittery walls on straights

for i = 1:N
    % Wrap-around indices safely
    if i == 1
        idx_prev = N - 1;
    else
        idx_prev = i - 1;
    end
    if i == N
        idx_next = 2;
    else
        idx_next = i + 1;
    end

    % 1. Tangent and Normal of the CURRENT driven line
    dx_fwd = splined_X(idx_next) - splined_X(idx_prev);
    dy_fwd = splined_Y(idx_next) - splined_Y(idx_prev);
    
    len = sqrt(dx_fwd^2 + dy_fwd^2);
    if len == 0, len = 1; end
    
    tx = dx_fwd / len;
    ty = dy_fwd / len;
    
    % Normal pointing "Left" of the driver
    nx = -ty;
    ny = tx;
    
    % 2. Determine turn direction using cross product
    dx1 = splined_X(i) - splined_X(idx_prev);
    dy1 = splined_Y(i) - splined_Y(idx_prev);
    cross_prod = dx1 * dy_fwd - dy1 * dx_fwd; 
    
    % 3. Apply the Asymmetric Rules with a Deadband for straights
    if cross_prod > turn_threshold % Firmly Turning LEFT
        dist_left = max_pull_inside;   % Left is inside (tight)
        dist_right = max_pull_outside; % Right is outside (wide)
        
    elseif cross_prod < -turn_threshold % Firmly Turning RIGHT
        dist_left = max_pull_outside;  % Left is outside (wide)
        dist_right = max_pull_inside;  % Right is inside (tight)
        
    else % Straightaway
        dist_left = max_pull_outside;  % Open up both sides
        dist_right = max_pull_outside; 
    end
    
    % 4. Project the physical walls
    left_bound_X(i) = splined_X(i) + nx * dist_left;
    left_bound_Y(i) = splined_Y(i) + ny * dist_left;
    
    right_bound_X(i) = splined_X(i) - nx * dist_right;
    right_bound_Y(i) = splined_Y(i) - ny * dist_right;
end

% --- Plotting the Asymmetric Track Map ---
% figure;
% hold on; grid on; axis equal;
% 
% % Plot Track Boundaries (Thick Grey Lines)
% plot(left_bound_X, left_bound_Y, '-', 'LineWidth', 2, 'Color', [0.6 0.6 0.6], 'DisplayName', 'Track Limits');
% plot(right_bound_X, right_bound_Y, '-', 'LineWidth', 2, 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');
% 
% % Plot Original Driven Line (Dashed Black Line)
% plot(splined_X, splined_Y, 'k--', 'LineWidth', 1, 'DisplayName', 'Driven Line (Apex Ref)');
% 
% % Plot Optimized Racing Line (Thick Red Line)
% plot(opt_X, opt_Y, 'r-', 'LineWidth', 2, 'DisplayName', 'Optimized Racing Line');
% 
% xlabel('X (meters)');
% ylabel('Y (meters)');
% title('Asymmetric Track Corridor Analysis');
% legend('Location', 'best');

end