function params = buildNominalParams(motorTable, m_burnout, aeroTable, t_burnout)
%BUILDNOMINALPARAMS  Every simulation parameter in one place.
%
%  All run_*.m scripts start from this struct. If a script needs a
%  different value for one experiment, it overrides that field locally
%  (e.g. run_smc_sweep.m sets the gains it sweeps).
%
%  Inputs come from loadRocketData (OpenRocket export):
%    motorTable  [time, thrust, prop mass]   m_burnout  dry mass [kg]
%    aeroTable   aero coefficients vs Mach   t_burnout  burn time [s]

%% -- 1. ROCKET GEOMETRY & MASS -------------------------------------------
params.Lref    = 0.160;           % reference length = body diameter [m]
params.Aref    = 0.0201;          % reference area = pi*r^2 [m^2]
params.Lrocket = 3.33;            % total rocket length [m]
params.Ixx     = 0.012;           % roll  MOI [kg m^2]
params.Iyy     = 0.850;           % pitch MOI [kg m^2]
params.Izz     = 0.850;           % yaw   MOI [kg m^2]
params.xcg     = aeroTable(1,9);  % fallback CG = initial CG from table [m]
params.m_inert = m_burnout;       % dry mass from CSV [kg]
params.aeroTable  = aeroTable;
params.motorTable = motorTable;
params.t_burnout  = t_burnout;

%% -- 2. ENVIRONMENT -------------------------------------------------------
params.g0           = 9.80665;
params.R_air        = 287.05;
params.gamma        = 1.4;
T_ambient_K         = 288.15;
params.speed_of_sound = sqrt(params.gamma * params.R_air * T_ambient_K);
params.windModel    = 'logarithmic';   % 'constant' | 'logarithmic' | 'dryden'
params.windDir_deg  = 270;             % wind FROM bearing [deg met.]
params.windSpeed10  = 0;               % speed at 10 m [m/s]
params.z0_roughness = 0.03;            % terrain roughness [m]

%% -- 3. APOGEE PREDICTION TABLE (4D: alt x Mach x deflection x inclination)
table_data = load(projectFile('data', 'apogee_table_4d.mat'));
params.apogee_delta_4d = table_data.apogee_delta;
params.alt_grid  = double(table_data.alt_grid(:));
params.mach_grid = double(table_data.mach_grid(:));
params.def_grid  = double(table_data.def_grid(:));   % double() needed for interpn
params.incl_grid = double(table_data.inc_grid(:));
params.max_deflection_deg = 60;                      % deflection at delta = 1.0

%% -- 4. AIRBRAKE AERODYNAMICS (CFD) ---------------------------------------
params.cfd_Mach  = [0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85];
params.cfd_delta = [0, 0.25, 0.50, 0.75, 1.0];       % 0-60 deg mapped to 0-1

% Total CD from CFD. Rows = Mach above, columns = deployment above.
raw_CD = [
    0.446784, 0.657490, 1.020000, 1.399297, 1.776435;  % M 0.40
    0.447388, 0.650148, 1.029177, 1.412706, 1.789008;  % M 0.45
    0.448465, 0.646283, 1.034710, 1.456166, 1.805239;  % M 0.50
    0.439217, 0.642690, 1.021037, 1.464842, 1.825660;  % M 0.55
    0.433216, 0.640186, 1.029273, 1.477620, 1.851422;  % M 0.60
    0.443270, 0.638743, 1.037631, 1.496001, 1.883319;  % M 0.65
    0.434580, 0.638732, 1.050824, 1.512007, 1.923296;  % M 0.70
    0.436587, 0.640397, 1.072333, 1.552898, 1.974155;  % M 0.75
    0.437776, 0.643725, 1.097985, 1.612904, 2.040497;  % M 0.80
    0.447283, 0.647053, 1.127243, 1.672369, 2.133260   % M 0.85
];

% Incremental CD from the airbrakes (subtract the retracted column)
cfd_delta_CD = raw_CD - raw_CD(:, 1);
[M_grid, D_grid] = ndgrid(params.cfd_Mach, params.cfd_delta);
params.ab_aero_interp = griddedInterpolant(M_grid, D_grid, cfd_delta_CD, 'makima', 'nearest');

%% -- 5. AIRBRAKE SYSTEM ---------------------------------------------------
params.ab_enable     = true;
params.ab_target_alt = 3048;           % target apogee [m]
params.ab_dt         = 0.05;           % controller step = coast max step [s]

% Not read anywhere in the current code (kept from earlier versions)
params.ab_n_panels   = 4;
params.ab_panel_area = 0.006;
params.ab_exp        = 1.0;

% Actuator limits
params.ab_act.rate_lim  = 0.266;       % max deployment change [fraction/s] (hardware limit set in flight code)
params.ab_act.deadzone  = 0.01;        % below this, treated as retracted
params.ab_act.delta_min = 0.0;
params.ab_act.delta_max = 1.0;

%% -- 6. CONTROLLER --------------------------------------------------------
params.ab_ctrl.type           = 'smc'; % 'smc' | 'pid' | 'bang_bang' | 'lqr' | 'open_loop'
params.ab_ctrl.coast_delay    = 2;     % wait after burnout before control [s]
params.ab_ctrl.min_deploy_alt = 1500;  % airbrakes forced closed below this [m]
params.ab_ctrl.last_delta     = 0;     % read by the apogee predictor (see README: known issue)
params.ab_ctrl.v_burnout      = -1;    % not read anywhere in the current code

% SMC (type = 'smc'). Tuned 23 Nov 2026 from run_smc_sweep at min deploy
% altitude 1500 m: c=0.30, K=2.0, Phi=15 gave -3.5 m (1 s delay) / +2.0 m (2 s).
params.ab_ctrl.c            = 0.3;     % weight on error vs error rate
params.ab_ctrl.K_smc        = 2.0;     % gain
params.ab_ctrl.Phi          = 15;      % boundary layer width [m]
params.ab_ctrl.error_cutoff = 0;       % stop deploying below this error [m]
params.ab_ctrl.v_ref        = 200;     % fallback burnout speed [m/s]
params.ab_ctrl.v_exp        = 2;       % gain scales with (V/v_ref)^v_exp

% Bang-bang (type = 'bang_bang')
params.ab_ctrl.deadband_m = 50;        % hysteresis band around target [m]

% PID (type = 'pid')
params.ab_ctrl.Kp       = 0.0005;      % [1/m]
params.ab_ctrl.Ki       = 0;           % [1/(m s)]
params.ab_ctrl.Kd       = 0;
params.ab_ctrl.integral = 0;

% Open loop (type = 'open_loop')
params.ab_ctrl.delay_s     = 1.0;      % after burnout before deploying [s]
params.ab_ctrl.duration_s  = 5.0;      % how long to deploy [s]
params.ab_ctrl.fixed_delta = 0.5;      % deployment fraction

% LQR (type = 'lqr')
params.ab_ctrl.K = [0.001, 0.052, 0.5]; % 1x3 gain on [alt_err; v_vert; delta]
end
