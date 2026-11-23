% =========================================================================
% CHECKAPOGEETABLE.M  —  4D lookup table sanity checker (was tester.m)
% =========================================================================
clear; clc;
addpath(fullfile(fileparts(mfilename('fullpath')), '..'));
setupPaths();
table_file = projectFile('data', 'apogee_table_4d.mat');

% Load the generated dataset
if ~exist(table_file, 'file')
    error('File %s not found.', table_file);
end
load(table_file);
% Variables loaded: apogee_delta, alt_grid, mach_grid, def_grid, inc_grid

[NumAlt, NumMach, NumDef, NumInc] = size(apogee_delta);
fprintf('Loaded 4D Grid: [%dx%dx%dx%d] (%d total points)\n\n', ...
    NumAlt, NumMach, NumDef, NumInc, numel(apogee_delta));

tolerance = 1e-4; 
violations_found = false;

%% 1. MACH 0 BOUNDARY CHECK
% At Mach = 0, the rocket has no kinetic energy, so delta apogee must be 0.
mach0_matrix = squeeze(apogee_delta(:, 1, :, :));
max_mach0_error = max(abs(mach0_matrix(:)));

fprintf('[CHECK 1/4] Mach 0 Boundary Condition: ');
if max_mach0_error > 1e-2
    fprintf('FAILED (Max error: %.4f m)\n', max_mach0_error);
    violations_found = true;
else
    fprintf('PASSED (Max error: %.4e m)\n', max_mach0_error);
end

%% 2. MACH MONOTONICITY CHECK
% Increasing Mach must always increase delta apogee.
mach_diff = diff(apogee_delta, 1, 2); % Derivative along Mach dimension
mach_violation_indices = find(mach_diff < -tolerance);

fprintf('[CHECK 2/4] Mach Monotonicity (Higher Speed -> Higher Apogee): ');
if ~isempty(mach_violation_indices)
    fprintf('FAILED (%d anomalies found)\n', length(mach_violation_indices));
    violations_found = true;
    % Print first sample violation details
    [i, j, k, l] = ind2sub(size(mach_diff), mach_violation_indices(1));
    fprintf('    Anomalous Behavior at: Alt=%.0fm, Mach=%.2f->%.2f, Def=%d°, Inc=%d°\n', ...
        alt_grid(i), mach_grid(j), mach_grid(j+1), def_grid(k), inc_grid(l));
else
    fprintf('PASSED\n');
end

%% 3. DEFLECTION MONOTONICITY CHECK
% Increasing airbrake deflection must always decrease delta apogee.
def_diff = diff(apogee_delta, 1, 3); % Derivative along Deflection dimension
def_violation_indices = find(def_diff > tolerance);

fprintf('[CHECK 3/4] Deflection Monotonicity (More Flaps -> Lower Apogee): ');
if ~isempty(def_violation_indices)
    fprintf('FAILED (%d anomalies found)\n', length(def_violation_indices));
    violations_found = true;
    [i, j, k, l] = ind2sub(size(def_diff), def_violation_indices(1));
    fprintf('    Anomalous Behavior at: Alt=%.0fm, Mach=%.2f, Def=%d°->%d°, Inc=%d°\n', ...
        alt_grid(i), mach_grid(j), def_grid(k), def_grid(k+1), inc_grid(l));
else
    fprintf('PASSED\n');
end

%% 4. INCLINATION MONOTONICITY CHECK
% Higher launch/flight angle deviation must decrease vertical apogee gain.
inc_diff = diff(apogee_delta, 1, 4); % Derivative along Inclination dimension
inc_violation_indices = find(inc_diff > tolerance);

fprintf('[CHECK 4/4] Inclination Monotonicity (Higher Slant -> Lower Vert Apogee): ');
if ~isempty(inc_violation_indices)
    fprintf('FAILED (%d anomalies found)\n', length(inc_violation_indices));
    violations_found = true;
    [i, j, k, l] = ind2sub(size(inc_diff), inc_violation_indices(1));
    fprintf('    Anomalous Behavior at: Alt=%.0fm, Mach=%.2f, Def=%d°, Inc=%d°->%d°\n', ...
        alt_grid(i), mach_grid(j), def_grid(k), inc_grid(l), inc_grid(l+1));
else
    fprintf('PASSED\n');
end

%% SUMMARY
fprintf('\n=========================================================\n');
if violations_found
    warning('Lookup table contains physical anomalies. Check integrator tolerances or physics functions.');
else
    disp('Verification successful. Lookup table is physically consistent and safe for deployment.');
end