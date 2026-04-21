%% =========================================================================
%  MASTER_TESTBENCH.M  —  SMC Parameter Sweep
% =========================================================================
clear; clc; close all;

%% ── 1. Load Heavy CSV Data Once ──────────────────────────────────────────
CSV_FILE = 'open_rocket_datas_9April';
fprintf('Loading CSV data...\n');
[motorTable, m_burnout, aeroTable_base, ~, ~] = loadRocketData(CSV_FILE);
t_burnout = motorTable(end, 1);

% Build the baseline parameters struct
baseParams = buildNominalParams(motorTable, m_burnout, aeroTable_base, t_burnout);

test_drag_mult = [0.9, 1.0, 1.1];      
test_c_vals    = [0.35, 0.4, 0.45];  
test_K_vals    = [1.2, 1.3];      
test_Phi_vals = [0, 5, 25, 50];

% Calculate total runs and pre-allocate the results structure
total_runs = length(test_drag_mult) * length(test_c_vals) * length(test_K_vals) * length(test_Phi_vals);
results_log = repmat(struct('run_id', 0, 'drag', 0, 'c', 0, 'K', 0, ...
                            'apogee', 0, 'error_m', 0), total_runs, 1);

fprintf('\nStarting Grid Search: %d total flights queued.\n', total_runs);
fprintf('------------------------------------------------------------\n');
fprintf('%-5s | %-5s | %-5s | %-5s | %-5s | %-8s | %-8s\n', 'Run', 'Drag', 'c', 'K', 'Phi', 'Apogee', 'Error');
fprintf('------------------------------------------------------------\n');

%% ── 3. Execute the Parameter Sweep ───────────────────────────────────────
run_idx = 1;
tic; % Start a timer for the whole batch

for drag = test_drag_mult
    for c = test_c_vals
        for K = test_K_vals
            for Phi = test_Phi_vals
                
                % -- A. Wipe persistent memory for a clean slate --
                clear airbrakeControl; 
                
                % -- B. Clone baseline and inject test variables --
                simParams = baseParams;
                simParams.aeroTable(:,2) = aeroTable_base(:,2) * drag;
                simParams.ab_ctrl.c      = c;
                simParams.ab_ctrl.K_smc  = K;
                simParams.ab_ctrl.Phi = Phi;
                
                % -- C. Run the physics engine --
                try
                    [t_data, X_data] = runFlight(simParams);
                    
                    % -- D. Extract the metrics we care about --
                    apogee = max(-X_data(:,3));
                    error_m = apogee - simParams.ab_target_alt;
                    
                    % -- E. Log the data --
                    results_log(run_idx).run_id  = run_idx;
                    results_log(run_idx).drag    = drag;
                    results_log(run_idx).c       = c;
                    results_log(run_idx).K       = K;
                    results_log(run_idx).Phi       = Phi;
                    results_log(run_idx).apogee  = apogee;
                    results_log(run_idx).error_m = error_m;
                    
                    % Print progress to console
                    fprintf('%-5d | %-5.1f | %-5.1f | %-5.1f | %-5.1f | %-8.1f | %-8.1f\n', ...
                            run_idx, drag, c, K, Phi, apogee, error_m);
                            
                catch ME
                    % If a specific combination crashes the ODE solver, log it and keep going
                    fprintf('%-5d | %-5.1f | %-5.1f | %-5.1f | CRASHED: %s\n', ...
                            run_idx, drag, c, K, ME.message);
                end
                
                run_idx = run_idx + 1;
            end
        end
    end
end

batch_time = toc;

resultsTable = struct2table(results_log);

filename = "results2.csv";
fprintf('Created results.csv');

writetable(resultsTable, filename)
