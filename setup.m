% Run this once per MATLAB session from the project root before using the simulator.
% Adds all subdirectories to the MATLAB path so functions resolve correctly.
root = fileparts(mfilename('fullpath'));
addpath(genpath(root));
fprintf('BFR Lapsim paths configured. Root: %s\n', root);
