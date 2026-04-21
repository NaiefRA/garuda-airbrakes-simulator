function params = buildNominalParams(motorTable, m_burnout, aeroTable, t_burnout)

params.Lref    = 0.160;           % Reference length = body diameter [m]
params.Aref    = 0.0201;   % Reference area = pi*r^2 [m^2]
params.Lrocket = 3.33;           % Total rocket length [m]

params.Ixx     = 0.012;          % Roll  MOI [kg·m^2]
params.Iyy     = 0.850;          % Pitch MOI [kg·m^2]
params.Izz     = 0.850;          % Yaw   MOI [kg·m^2]

params.xcg     = aeroTable(1,9); % fallback CG = initial CG from table [m]
params.m_inert = m_burnout;      % dry mass from CSV [kg]

params.aeroTable  = aeroTable;
params.motorTable = motorTable;
params.t_burnout  = t_burnout;

%% ── 3.  ENVIRONMENT ─────────────────────────────────────────────────────
params.g0           = 9.80665;
params.R_air        = 287.05;
params.gamma        = 1.4;
params.windModel    = 'logarithmic';   % 'constant' | 'logarithmic' | 'dryden'
params.windDir_deg  = 270;             % wind FROM bearing [deg met.]
params.windSpeed10  = 0;             % speed at 10 m [m/s]
params.z0_roughness = 0.03;            % terrain roughness [m]

%% -- 4. AIRBRAKE SETTINGS ------------------------------------------------
params.ab_enable = true;
params.ab_target_alt = 3060;

params.ab_n_panels = 4;
params.ab_panel_area = 0.006;
params.ab_exp = 1.0;

params.ab_act.rate_lim = 0.5; % deployment change per sec
params.ab_act.deadzone = 0.01; %below this fraction the ab is treated as retracted
params.ab_act.delta_min = 0.0;
params.ab_act.delta_max = 1.0;
params.ab_dt = 0.05;    %should match coast  max step

% optional controller
params.ab_ctrl.type = 'smc'; % {bang_bang, PID, LQR, open_loop, custom}

params.ab_ctrl.coast_delay = 2;

% Bang-bang settings
params.ab_ctrl.deadband_m  = 50;      % [m] hysteresis band around target
params.ab_ctrl.last_delta  = 0;       % internal state (hold value)

% PID settings (used when type='pid')
params.ab_ctrl.Kp       = 0.0005;      % proportional gain [1/m]
params.ab_ctrl.Ki       = 0;     % integral gain [1/(m·s)]
params.ab_ctrl.Kd       = 0;      % derivative gain
params.ab_ctrl.integral = 0;          % integral accumulator

% Open-loop settings (used when type='open_loop')
params.ab_ctrl.delay_s    = 1.0;      % [s] after burnout before deploying
params.ab_ctrl.duration_s = 5.0;      % [s] how long to deploy
params.ab_ctrl.fixed_delta = 0.5;     % deployment fraction

% LQR settings (used when type='lqr') — fill in your own K matrix
params.ab_ctrl.K = [0.001, 0.052, 0.5];  % 1×3 gain vector

% SMC settings (used when type = 'smc')
params.ab_ctrl.c = 0.5;  % preference given to error vs error derivative
params.ab_ctrl.K_smc = 1.0; % scaling factor
params.ab_ctrl.Phi = 100; % normalization factor
params.ab_ctrl.error_cutoff = 0; % cutoff in error value to stop airbrake deflection (to prevent undershoot)


end