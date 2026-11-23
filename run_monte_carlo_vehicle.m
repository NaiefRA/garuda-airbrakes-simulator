%% =========================================================================
%  RUN_MONTE_CARLO_VEHICLE.M  —  Vehicle dispersion Monte Carlo (was monteCarlo_2.m)
%  Disperses launch angles, wind, mass, CD, thrust, CG and inertia.
%  Writes results/mc_results.csv; plots error, |error| and tornado charts.
%
%  Runs N_RUNS independent trajectories, each with randomly perturbed inputs.
%  Evaluates active airbrake controller robustness (IREC scores |apogee error|).
%
%  HOW TO RUN:
%    1. Run. Expect ~0.3 s per run → 500 runs ≈ 2-3 minutes.
%% =========================================================================
clear; clc; close all;
setupPaths();
clear motorInterp;

%% ── 1.  LOAD BASELINE PARAMS (using centralized function) ────────────────
CSV_FILE = 'open_rocket_datas_9April.csv';
[motorTable, m_burnout, aeroTable_base, ~, ~] = loadRocketData(projectFile('data', CSV_FILE));
t_burnout_nom = motorTable(end,1);

% This loads the 4D table, environmental constants, and SMC controller configs
nom = buildNominalParams(motorTable, m_burnout, aeroTable_base, t_burnout_nom);

% Nominal launch angles (override if needed)
nom.elevation_deg = 84;
nom.azimuth_deg   = 0;

%% ── 2.  DISPERSION TABLE  (1-sigma values) ───────────────────────────────
%  Each row:  { display_name,  field_path,  sigma,  distribution }
disp_table = {
%   Label                    sigma    dist
    'Elevation angle [deg]', 0.5,    'normal';   % launch rail/pad scatter
    'Azimuth angle [deg]',   2.0,    'normal';   % rail heading uncertainty
    'Wind speed [m/s]',      2.0,    'normal';   % met. measurement error
    'Wind direction [deg]',  15.0,   'normal';   % wind vane uncertainty
    'Dry mass [kg]',         0.3,    'normal';   % manufacturing tolerance
    'CD multiplier [-]',     0.05,   'normal';   % 5% aero model uncertainty
    'Thrust multiplier [-]', 0.03,   'normal';   % 3% motor lot-to-lot (~9% 3-sigma)
    'CG location [m]',       0.015,  'normal';   % mass budget uncertainty
    'Iyy/Izz [kg·m²]',       0.05,   'normal';   % inertia model error
};
N_DISP = size(disp_table, 1);

%% ── 3.  RUN SETTINGS ─────────────────────────────────────────────────────
N_RUNS     = 200;    % number of Monte Carlo samples
RNG_SEED   = 42;     % set to 0 for truly random each run
SAVE_CSV   = true;   % write mc_results.csv
if RNG_SEED > 0;  rng(RNG_SEED, 'twister');  end

%% ── 4.  ODE OPTIONS (slightly relaxed for speed) ─────────────────────────
opts_boost = odeset('RelTol',1e-4, 'AbsTol',1e-5, ...
                    'MaxStep',0.02, 'InitialStep',0.001);
absTol_c = [0.01;0.01;0.01; 0.001;0.001;0.001; 1e-6;1e-6;1e-6;1e-6; 1e-4;1e-4;1e-4];
if nom.ab_enable; absTol_c = [absTol_c; 1e-3]; end % add airbrake tolerance
opts_coast = odeset('RelTol',1e-4, 'AbsTol',absTol_c, ...
                    'MaxStep',nom.ab_dt,  'InitialStep',0.05);

%% ── 5.  STORAGE ──────────────────────────────────────────────────────────
land_N     = nan(N_RUNS,1);   
land_E     = nan(N_RUNS,1);   
apogee     = nan(N_RUNS,1);   
err_m      = nan(N_RUNS,1);   % Apogee error from target
abs_err    = nan(N_RUNS,1);   % |apogee error| (what IREC scores)
max_speed  = nan(N_RUNS,1);   
t_flight   = nan(N_RUNS,1);   
failed     = false(N_RUNS,1); 
samples    = nan(N_RUNS, N_DISP);


%% ── 6.  MAIN LOOP ────────────────────────────────────────────────────────
fprintf('Monte Carlo: %d runs\n', N_RUNS);
fprintf('%-4s | %-8s | %-8s | %-8s | %-8s\n','Run','Apogee','Err [m]','|Err| [m]','Time [s]');
fprintf('%s\n', repmat('-',1,52));
t_wall_start = tic;

for i = 1:N_RUNS
    %% ── 6a. Draw random samples ─────────────────────────────────────────
    s = randn(N_DISP, 1);    
    for d = 1:N_DISP
        if strcmp(disp_table{d,3}, 'uniform')
            s(d) = (rand()*2 - 1) * 3;   
        end
    end
    samples(i,:) = s';
    dElev    = s(1) * disp_table{1,2};
    dAz      = s(2) * disp_table{2,2};
    dWspeed  = s(3) * disp_table{3,2};
    dWdir    = s(4) * disp_table{4,2};
    dMass    = s(5) * disp_table{5,2};
    dCD      = s(6) * disp_table{6,2};   % fractional multiplier
    dThrust  = s(7) * disp_table{7,2};   % fractional multiplier
    dXcg     = s(8) * disp_table{8,2};
    dIyy     = s(9) * disp_table{9,2};
    
    %% ── 6b. Build perturbed params ──────────────────────────────────────
    p = nom;   
    p.windSpeed10  = max(0, nom.windSpeed10 + dWspeed);
    p.windDir_deg  = nom.windDir_deg + dWdir;
    p.m_inert = max(1.0, nom.m_inert + dMass);
    p.Iyy     = max(0.01, nom.Iyy + dIyy);
    p.Izz     = max(0.01, nom.Izz + dIyy);   
    p.xcg = max(0.1*nom.Lrocket, min(0.9*nom.Lrocket, nom.xcg + dXcg));
    
    p.aeroTable = nom.aeroTable;
    p.aeroTable(:,2) = nom.aeroTable(:,2) * (1 + dCD); 
    
    p.motorTable = nom.motorTable;
    p.motorTable(:,2) = max(0, nom.motorTable(:,2) * (1 + dThrust));
    
    %% ── 6c. Perturbed initial conditions ────────────────────────────────
    elev_i = nom.elevation_deg + dElev;
    az_i   = nom.azimuth_deg   + dAz;
    q0_i = launchQuaternion(elev_i, az_i);
    
    if p.ab_enable
        x0_i = [[0;0;0]; [0;0;0]; q0_i; [0;0;0]; 0];
    else
        x0_i = [[0;0;0]; [0;0;0]; q0_i; [0;0;0]];
    end
    t_bo_i = p.motorTable(end,1);
    
    %% ── 6d. Integrate ───────────────────────────────────────────────────
    try
        % Phase 1: boost
        [~, X_b_i] = ode23(@(t,x) rocketEOM(t,x,p), ...
                            [0, t_bo_i], x0_i, opts_boost);
        x_bo_i = X_b_i(end,:)';
        x_bo_i(7:10) = x_bo_i(7:10) / norm(x_bo_i(7:10));
        
        % Phase 2: coast
        clear airbrakeControl; % Wipe persistent state
        opts_c_i = odeset(opts_coast, ...
            'Events', @(t,x) groundEvent(t, x, t_bo_i));
        [t_c_i, X_c_i] = ode113(@(t,x) rocketEOM(t,x,p), ...
                                  [t_bo_i, t_bo_i+400], x_bo_i, opts_c_i);
                                  
        % Record outputs
        land_N(i)    = X_c_i(end,1);
        land_E(i)    = X_c_i(end,2);
        t_flight(i)  = t_c_i(end);
        
        alt_coast    = -X_c_i(:,3);
        apogee(i)    = max(alt_coast);
        err_m(i)     = apogee(i) - p.ab_target_alt;
        
        abs_err(i) = abs(err_m(i));   % IREC scores |apogee error|
        
        spd_b = sqrt(sum(X_b_i(:,4:6).^2, 2));
        spd_c = sqrt(sum(X_c_i(:,4:6).^2, 2));
        max_speed(i) = max([spd_b; spd_c]);
        
        if mod(i,10)==0 || i==1
            fprintf('%-4d | %-8.1f | %-8.1f | %-8.1f | %-8.2f\n', ...
                    i, apogee(i), err_m(i), abs_err(i), t_flight(i));
        end
    catch ME
        failed(i) = true;
        fprintf('Run %d FAILED: %s\n', i, ME.message);
    end
end
t_wall_total = toc(t_wall_start);
n_good = sum(~failed);
fprintf('\n%s\n', repmat('=',1,52));
fprintf('Completed: %d/%d runs in %.1f s (%.2f s/run)\n', ...
        n_good, N_RUNS, t_wall_total, t_wall_total/n_good);

%% ── 7.  FILTER VALID RUNS ────────────────────────────────────────────────
ok = ~failed & ~isnan(land_N) & ~isnan(apogee);
lN = land_N(ok);   lE = land_E(ok);
ap = apogee(ok);   er = err_m(ok);  sc = abs_err(ok);
ms = max_speed(ok); tf = t_flight(ok);

%% ── 8.  STATISTICS ───────────────────────────────────────────────────────
fprintf('\n--- Apogee Control Robustness (%d valid runs) ---\n', sum(ok));
fprintf('  Target        : %.1f m\n', nom.ab_target_alt);
fprintf('  Mean Error    : %+.1f m\n', mean(er));
fprintf('  Std Dev       : %.1f m\n', std(er));
fprintf('  95%% CI        : [%.0f, %.0f] m\n', prctile(er,2.5), prctile(er,97.5));
fprintf('  Undershoots   : %d (%.1f%%)\n', sum(er < 0), sum(er < 0)/sum(ok)*100);
fprintf('  Mean |Err|    : %.1f m\n', mean(sc));

%% ── 9.  SENSITIVITY ANALYSIS ─────────────────────────────────────────────
sens_apogee = zeros(N_DISP,1);
sens_land   = zeros(N_DISP,1);
s_ok = samples(ok,:);
ap_c = ap - mean(ap);      
lr_c = sqrt(lN.^2 + lE.^2) - mean(sqrt(lN.^2 + lE.^2));
for d = 1:N_DISP
    x_d = s_ok(:,d);
    if std(x_d) > 0
        sens_apogee(d) = (x_d' * ap_c) / (x_d' * x_d) * disp_table{d,2};
        sens_land(d)   = (x_d' * lr_c) / (x_d' * x_d) * disp_table{d,2};
    end
end

%% ── 10.  SAVE CSV ────────────────────────────────────────────────────────
if SAVE_CSV
    header = 'run,land_N,land_E,apogee,error,abs_error,max_speed,failed';
    fid = fopen(projectFile('results', 'mc_results.csv'),'w');
    fprintf(fid, '%s\n', header);
    for i = 1:N_RUNS
        fprintf(fid, '%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n', ...
                i, land_N(i), land_E(i), apogee(i), err_m(i), abs_err(i), max_speed(i), failed(i));
    end
    fclose(fid);
    fprintf('\nResults saved to results/mc_results.csv\n');
end

%% ── 11.  PLOTS ───────────────────────────────────────────────────────────
% Figure 1: Apogee Error Distribution (Controller Focus)
figure('Name','Controller Robustness','NumberTitle','off','Position',[100 100 800 400]);
subplot(1,2,1);
histogram(er, 30, 'FaceColor',[0.2 0.6 0.4], 'EdgeColor','white');
xline(0, 'k-', 'Target', 'LineWidth',1.5, 'LabelVerticalAlignment','top');
xline(mean(er), 'r--', 'Mean', 'LineWidth',1.2);
xlabel('Apogee Error [m]'); ylabel('Count');
title(sprintf('Apogee Error (Undershoots: %.1f%%)', sum(er < 0)/sum(ok)*100));
grid on;

subplot(1,2,2);
histogram(sc, 30, 'FaceColor',[0.8 0.4 0.2], 'EdgeColor','white');
xline(mean(sc), 'r--', 'Mean', 'LineWidth',1.2);
xlabel('|Apogee error| [m] (what IREC scores)'); ylabel('Count');
title(sprintf('|Apogee error|\nMean: %.1f m', mean(sc)));
grid on;

% Figure 2: Tornado Chart
figure('Name','MC Sensitivity','NumberTitle','off','Position',[50 700 900 500]);
labels = disp_table(:,1);
[~, ord_a] = sort(abs(sens_apogee), 'descend');
[~, ord_l] = sort(abs(sens_land),   'descend');
subplot(1,2,1);
barh(sens_apogee(ord_a), 'FaceColor',[0.2 0.5 0.8]);
set(gca,'YTick',1:N_DISP,'YTickLabel',labels(ord_a));
xlabel('Apogee change per 1\sigma input [m]');
title('Apogee sensitivity');
grid on;  xline(0,'k-');
subplot(1,2,2);
barh(sens_land(ord_l), 'FaceColor',[0.7 0.3 0.2]);
set(gca,'YTick',1:N_DISP,'YTickLabel',labels(ord_l));
xlabel('Landing range change per 1\sigma input [m]');
title('Landing range sensitivity');
grid on;  xline(0,'k-');
sgtitle('Tornado chart — input uncertainty driver analysis');

% launchQuaternion and groundEvent now live in src/sim/ as shared files.
