%% =========================================================================
%  RUN_MONTE_CARLO_CONTROLLER.M  —  SMC robustness Monte Carlo (was monteCarlo.m)
%  Disperses thrust, drag, mass, elevation, wind, coast delay and min deploy
%  altitude. Plots error histogram, correlation tornado, thrust vs error.
% =========================================================================
clear; clc; close all;
setupPaths();
clear motorInterp;

%% ── 1. Load Baseline Params ──────────────────────────────────────────────
CSV_FILE = 'open_rocket_datas_9April.csv';
fprintf('Loading CSV data and initializing 4D tables...\n');
[motorTable, m_burnout, aeroTable_base, ~, ~] = loadRocketData(projectFile('data', CSV_FILE));
t_burnout_nom = motorTable(end,1);

nom = buildNominalParams(motorTable, m_burnout, aeroTable_base, t_burnout_nom);

% Nominal launch setup
nom.elevation_deg = 84;
nom.azimuth_deg   = 0;

%% ── 2. Dispersion Table ──────────────────────────────────────────────────
% { Label, Sigma/Bound, Distribution }
disp_table = {
    'Thrust Multiplier [-]', 0.02,  'normal';   % Motor lot variation
    'Drag Multiplier [-]',   0.05,  'normal';   % Aero uncertainty
    'Dry Mass [kg]',         0.3,   'normal';   % Weight budget
    'Launch Elevation [deg]',0.5,   'normal';   % Rail setup error
    'Wind Speed [m/s]',      4.0,   'normal';   % (Will be absolute val'd)
    'Wind Direction [deg]',  180,   'uniform';  % 0 to 360 variation
    'Coast Delay [s]',       0.5,   'normal';   % Deployment timing jitter
    'Min Deploy Alt [m]',    150,   'normal';   % Sensor/altimeter bias
};
N_DISP = size(disp_table, 1);

%% ── 3. Run Settings ──────────────────────────────────────────────────────
N_RUNS     = 300;    
RNG_SEED   = 101;     % Set to 0 for random seed
SAVE_CSV   = true;   
if RNG_SEED > 0;  rng(RNG_SEED, 'twister');  end

% ODE Options
opts_boost = odeset('RelTol',1e-4, 'AbsTol',1e-5, 'MaxStep',0.02);
absTol_c = [0.01;0.01;0.01; 0.001;0.001;0.001; 1e-6;1e-6;1e-6;1e-6; 1e-4;1e-4;1e-4; 1e-3];
opts_coast = odeset('RelTol',1e-4, 'AbsTol',absTol_c, 'MaxStep',nom.ab_dt);

%% ── 4. Storage ───────────────────────────────────────────────────────────
land_N     = nan(N_RUNS,1);   
land_E     = nan(N_RUNS,1);   
apogee     = nan(N_RUNS,1);   
err_m      = nan(N_RUNS,1);   
abs_err    = nan(N_RUNS,1);   % |apogee error| (what IREC scores)
failed     = false(N_RUNS,1); 
samples    = nan(N_RUNS, N_DISP);


%% ── 5. Main Loop ─────────────────────────────────────────────────────────
fprintf('\nStarting Robustness Monte Carlo: %d flights\n', N_RUNS);
fprintf('------------------------------------------------------------\n');
fprintf('%-4s | %-8s | %-8s | %-8s\n','Run','Apogee','Err [m]','|Err| [m]');
fprintf('------------------------------------------------------------\n');

t_wall_start = tic;

for i = 1:N_RUNS
    % 1. Draw Samples
    s = randn(N_DISP, 1);    
    for d = 1:N_DISP
        if strcmp(disp_table{d,3}, 'uniform')
            s(d) = (rand()*2 - 1); % -1 to +1 range 
        end
    end
    samples(i,:) = s';
    
    dThrust  = s(1) * disp_table{1,2};
    dDrag    = s(2) * disp_table{2,2};
    dMass    = s(3) * disp_table{3,2};
    dElev    = s(4) * disp_table{4,2};
    dWspeed  = s(5) * disp_table{5,2};
    dWdir    = s(6) * disp_table{6,2};
    dDelay   = s(7) * disp_table{7,2};
    dMinAlt  = s(8) * disp_table{8,2};
    
    % 2. Build Perturbed Parameters
    p = nom;   
    
    % Core Physics
    p.motorTable(:,2) = max(0, nom.motorTable(:,2) * (1 + dThrust));
    p.aeroTable(:,2)  = nom.aeroTable(:,2) * (1 + dDrag); 
    p.m_inert         = max(1.0, nom.m_inert + dMass);
    
    % Environment
    p.windSpeed10     = abs(nom.windSpeed10 + dWspeed); % Half-normal
    p.windDir_deg     = wrapTo360(nom.windDir_deg + dWdir);
    
    % Controller Robustness Parameters
    p.ab_ctrl.coast_delay    = max(0.1, nom.ab_ctrl.coast_delay + dDelay);
    p.ab_ctrl.min_deploy_alt = max(500, nom.ab_ctrl.min_deploy_alt + dMinAlt);
    
    % Initial Conditions
    elev_i = nom.elevation_deg + dElev;
    q0_i = launchQuaternion(elev_i, nom.azimuth_deg);
    x0_i = [[0;0;0]; [0;0;0]; q0_i; [0;0;0]; 0];
    t_bo_i = p.motorTable(end,1);
    
    % 3. Integrate
    try
        [~, X_b_i] = ode23(@(t,x) rocketEOM(t,x,p), [0, t_bo_i], x0_i, opts_boost);
        x_bo_i = X_b_i(end,:)';
        x_bo_i(7:10) = x_bo_i(7:10) / norm(x_bo_i(7:10));
        
        clear airbrakeControl; % Wipe persistent states for clean flight
        opts_c_i = odeset(opts_coast, 'Events', @(t,x) groundEvent(t, x, t_bo_i));
        [~, X_c_i] = ode113(@(t,x) rocketEOM(t,x,p), [t_bo_i, t_bo_i+400], x_bo_i, opts_c_i);
                                  
        % 4. Record Metrics
        land_N(i) = X_c_i(end,1);
        land_E(i) = X_c_i(end,2);
        
        apogee(i) = max(-X_c_i(:,3));
        err_m(i)  = apogee(i) - p.ab_target_alt;
        
        abs_err(i) = abs(err_m(i));   % IREC scores |apogee error|
        
        if mod(i, 20) == 0 || i == 1
            fprintf('%-4d | %-8.1f | %+8.1f | %-8.1f\n', i, apogee(i), err_m(i), abs_err(i));
        end
    catch ME
        failed(i) = true;
        fprintf('Run %d FAILED: %s\n', i, ME.message);
    end
end
t_wall_total = toc(t_wall_start);
n_good = sum(~failed);
fprintf('------------------------------------------------------------\n');
fprintf('Completed %d/%d runs in %.1f s (%.2f s/run)\n', n_good, N_RUNS, t_wall_total, t_wall_total/n_good);

%% ── 6. Filter & Analyze ──────────────────────────────────────────────────
ok = ~failed & ~isnan(apogee);
ap = apogee(ok);  er = err_m(ok);  sc = abs_err(ok);
s_ok = samples(ok,:);

fprintf('\n--- Robustness Results ---\n');
fprintf('  Target     : %.1f m\n', nom.ab_target_alt);
fprintf('  Mean Error : %+.1f m\n', mean(er));
fprintf('  Std Dev    : %.1f m\n', std(er));
fprintf('  95%% CI     : [%.0f, %.0f] m\n', prctile(er, 2.5), prctile(er, 97.5));
fprintf('  Mean |Err|  : %.1f m\n', mean(sc));
fprintf('  Undershoots: %.1f%%\n', sum(er < 0)/sum(ok)*100);

%% ── 7. Sensitivity (Tornado) Math ────────────────────────────────────────
% Calculate correlation coefficients between inputs and apogee error
sens = zeros(N_DISP, 1);
for d = 1:N_DISP
    r = corrcoef(s_ok(:,d), er);
    sens(d) = r(1,2); 
end

%% ── 8. Plots ─────────────────────────────────────────────────────────────
% Plot 1: Apogee Error Histogram
figure('Name','Controller Robustness','Position',[100, 100, 900, 400]);
subplot(1,2,1);
histogram(er, 35, 'FaceColor',[0.2, 0.6, 0.4], 'EdgeColor','w');
xline(0, 'k-', 'Target', 'LineWidth', 1.5, 'LabelVerticalAlignment','top');
xline(mean(er), 'r--', 'Mean', 'LineWidth', 1.2);
xlabel('Apogee Error [m]'); ylabel('Frequency');
title('Performance Under Perturbation');
grid on;

% Plot 2: Tornado Chart (Correlation)
subplot(1,2,2);
[~, ord] = sort(abs(sens), 'ascend');
barh(sens(ord), 'FaceColor', [0.3, 0.5, 0.7]);
set(gca, 'YTick', 1:N_DISP, 'YTickLabel', disp_table(ord,1));
xlabel('Correlation Coefficient (r) with Apogee Error');
title('What causes missed targets?');
grid on;

% Plot 3: Specific deep-dive (Thrust vs Error)
figure('Name','Driver Analysis','Position',[150, 150, 500, 450]);
thrust_samples = s_ok(:,1) * disp_table{1,2} * 100; % Convert to % change
scatter(thrust_samples, er, 30, sc, 'filled', 'MarkerFaceAlpha', 0.7);
xline(0, 'k--'); yline(0, 'k--');
xlabel('Thrust Variation [%]'); ylabel('Apogee Error [m]');
title('Thrust Impact on Apogee');
colormap(flipud(hot));
cb = colorbar; cb.Label.String = '|Apogee error| [m]';
grid on;

% launchQuaternion and groundEvent now live in src/sim/ as shared files.
