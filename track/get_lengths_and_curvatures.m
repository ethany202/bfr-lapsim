function [lengths, curvatures] = get_lengths_and_curvatures(coords, is_closed)
    % Converts an Nx2 matrix of (x, y) coordinates into segment lengths and curvatures.
    %
    % Parameters:
    %   coords    - Nx2 matrix of [x, y] coordinates.
    %   is_closed - Boolean flag. If true, wraps the track around for the 
    %               final curvature calculations. (Default: true)
    %
    % Returns:
    %   lengths    - Distance from the current point to the next.
    %   curvatures - Signed curvature at each point (+ is left, - is right).

    % Set default argument for is_closed if not provided
    if nargin < 2
        is_closed = true;
    end
    
    num_points = size(coords, 1);
    
    %% Calculate lengths (distances to the next point)
    if is_closed
        % Append the first point to the end to close the loop
        points_extended = [coords; coords(1, :)];
    else
        points_extended = coords;
    end
    
    % Calculate the difference between consecutive points
    diffs = diff(points_extended);
    
    % Calculate Euclidean distance for each segment
    % (Note: vecnorm requires MATLAB R2017b or newer. For older versions, 
    % use: lengths = sqrt(sum(diffs.^2, 2)); )
    lengths = vecnorm(diffs, 2, 2); 
    
    %% Calculate curvatures using Menger curvature
    curvatures = zeros(num_points, 1);
    
    for i = 1:num_points
        % Handle open track boundaries
        if ~is_closed && (i == 1 || i == num_points)
            continue; % Leave as 0
        end
        
        % Get the previous, current, and next indices safely
        if i == 1
            i_prev = num_points;
        else
            i_prev = i - 1;
        end
        
        if i == num_points
            i_next = 1;
        else
            i_next = i + 1;
        end
        
        % Extract the three points
        p_prev = coords(i_prev, :);
        p_curr = coords(i, :);
        p_next = coords(i_next, :);
        
        % Side lengths of the triangle
        a = norm(p_curr - p_prev);
        b = norm(p_next - p_curr);
        c = norm(p_next - p_prev);
        
        % Avoid division by zero if points are identical
        if a * b * c == 0
            curvatures(i) = 0.0;
            continue;
        end
        
        % Cross product (2 * Area of the triangle)
        % This gives us SIGNED curvature (+ for left, - for right)
        cross_product = p_prev(1) * (p_curr(2) - p_next(2)) + ...
                        p_curr(1) * (p_next(2) - p_prev(2)) + ...
                        p_next(1) * (p_prev(2) - p_curr(2));
                        
        curvatures(i) = (2 * cross_product) / (a * b * c);
    end
end