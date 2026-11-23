%% =========================================================================
%  RUN_FLIGHT.M  --  Single 6-DOF flight, with or without airbrakes
%  (replaces main_sim.m and main_sim_controller.m)
%
%  All parameters live in config/buildNominalParams.m. This script only
%  picks the data file and whether the airbrakes are on.
%% =========================================================================
clear; clc; close all;
clear motorInterp airbrakeControl;
setupPaths();
set(groot, 'defaultFigureColor', 'w');
set(groot, 'defaultAxesColor', 'w');

%% -- Run settings ---------------------------------------------------------
AIRBRAKES = true;     % false = passive flight (no airbrakes)
CSV_FILE  = 'open_rocket_datas_9April.csv';

%% -- Load data & parameters -----------------------------------------------
[motorTable, m_burnout, aeroTable, alt_ref, t_ref] = loadRocketData(projectFile('data', CSV_FILE));
t_burnout = motorTable(end, 1);
params = buildNominalParams(motorTable, m_burnout, aeroTable, t_burnout);
params.ab_enable = AIRBRAKES;

%% -- Simulate -------------------------------------------------------------
printStaticMargin(params);

tic;
[t_all, X_all] = runFlight(params);
fprintf('Flight simulated in %.2f s wall time\n', toc);
fprintf('Total flight: %.2f s | %d steps\n', t_all(end), length(t_all));
fprintf('Apogee: %.1f m', max(-X_all(:,3)));
if AIRBRAKES
    fprintf(' (target %.0f m, error %+.1f m)', params.ab_target_alt, max(-X_all(:,3)) - params.ab_target_alt);
end
fprintf('\n');

%% -- Post-process & plot --------------------------------------------------
results = postProcess(t_all, X_all, params);
plotResults(t_all, X_all, results, params, alt_ref, t_ref);

if params.ab_enable && size(X_all, 2) >= 14
    plotAirbrake(t_all, X_all, results, params);
end

% Compare to OpenRocket reference altitude
if ~isempty(alt_ref) && ~isempty(t_ref)
    figure('Name','Altitude validation','NumberTitle','off');
    plot(t_all, results.altitude, 'b-', 'LineWidth',1.5); hold on;
    plot(t_ref, alt_ref, 'r--', 'LineWidth',1.5);
    xlabel('Time [s]'); ylabel('Altitude [m]');
    title('Simulated vs reference altitude');
    legend('6-DOF simulation','Reference (CSV)','Location','best');
    grid on;
end
