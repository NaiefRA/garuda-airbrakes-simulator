%% =========================================================================
%  RUN_SMC_SWEEP.M  —  SMC parameter grid search (was master_testbench.m)
%  Writes results/tuning_results_SMC.csv
% =========================================================================
clear; clc; close all;
setupPaths();

%% ── 1. Load Data & Base Params ───────────────────────────────────────────
CSV_FILE = 'open_rocket_datas_9April.csv';
fprintf('Loading CSV data...\n');
[motorTable, m_burnout, aeroTable_base, ~, ~] = loadRocketData(projectFile('data', CSV_FILE));
t_burnout = motorTable(end, 1);
baseParams = buildNominalParams(motorTable, m_burnout, aeroTable_base, t_burnout);

%% ── 2. Define Grid Search Space ──────────────────────────────────────────
% --- High-Resolution Grid Search ---
test_c_vals        = [0.2, 0.25, 0.30];        % aggression 
test_K_vals        = [2.0, 2.5, 3];            % total authority
test_Phi_vals      = [10, 15, 20];             % PD deadband width
test_min_alt_vals  = [1500, 1750, 2000];       % initial deployment altitude
test_rate_lim_vals = [0.266];                  % Hardware rate limit
test_delay_vals    = [1.0];              

total_runs = length(test_c_vals) * length(test_K_vals) * length(test_Phi_vals) * ...
             length(test_min_alt_vals) * length(test_rate_lim_vals) * length(test_delay_vals);

results_log = repmat(struct('run_id', 0, 'c', 0, 'K', 0, 'Phi', 0, ...
                            'min_alt', 0, 'rate_lim', 0, 'delay', 0, ...
                            'apogee', 0, 'error_m', 0), total_runs, 1);

fprintf('\nStarting Grid Search: %d total flights queued.\n', total_runs);
fprintf('--------------------------------------------------------------------------------------\n');
fprintf('%-4s | %-4s | %-4s | %-4s | %-7s | %-8s | %-5s | %-8s | %-8s\n', ...
        'Run', 'c', 'K', 'Phi', 'Min Alt', 'Rate Lim', 'Delay', 'Apogee', 'Error');
fprintf('--------------------------------------------------------------------------------------\n');

%% ── 3. Execute the Parameter Sweep ───────────────────────────────────────
run_idx = 1;
tic;

for c = test_c_vals
    for K = test_K_vals
        for Phi = test_Phi_vals
            for min_alt = test_min_alt_vals
                for rate_lim = test_rate_lim_vals
                    for delay = test_delay_vals
                        
                        clear airbrakeControl; 
                        
                        % Inject test variables
                        simParams = baseParams;
                        simParams.ab_ctrl.c              = c;
                        simParams.ab_ctrl.K_smc          = K;
                        simParams.ab_ctrl.Phi            = Phi;
                        simParams.ab_ctrl.min_deploy_alt = min_alt;
                        simParams.ab_act.rate_lim        = rate_lim;
                        simParams.ab_ctrl.coast_delay    = delay;
                        
                        try
                            [~, X_data] = runFlight(simParams);
                            
                            apogee = max(-X_data(:,3));
                            error_m = apogee - simParams.ab_target_alt;
                            
                            results_log(run_idx).run_id   = run_idx;
                            results_log(run_idx).c        = c;
                            results_log(run_idx).K        = K;
                            results_log(run_idx).Phi      = Phi;
                            results_log(run_idx).min_alt  = min_alt;
                            results_log(run_idx).rate_lim = rate_lim;
                            results_log(run_idx).delay    = delay;
                            results_log(run_idx).apogee   = apogee;
                            results_log(run_idx).error_m  = error_m;
                            
                            fprintf('%-4d | %-4.2f | %-4.1f | %-4.1f | %-7.0f | %-8.3f | %-5.1f | %-8.1f | %+8.1f\n', ...
                                    run_idx, c, K, Phi, min_alt, rate_lim, delay, apogee, error_m);
                                    
                        catch ME
                            fprintf('%-4d | %-4.2f | %-4.1f | %-4.1f | %-7.0f | %-8.3f | %-5.1f | CRASHED: %s\n', ...
                                    run_idx, c, K, Phi, min_alt, rate_lim, delay, ME.message);
                        end
                        
                        run_idx = run_idx + 1;
                    end
                end
            end
        end
    end
end

batch_time = toc;
resultsTable = struct2table(results_log);
filename = projectFile('results', 'tuning_results_SMC.csv');
writetable(resultsTable, filename)
fprintf('\nFinished %d runs in %.1f seconds. Created %s\n', total_runs, batch_time, filename);