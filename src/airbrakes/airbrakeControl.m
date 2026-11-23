function delta_cmd = airbrakeControl(t, state, params)
% AIRBRAKECONTROLLER  Airbrake deployment controller using 4D Interpolation.

persistent int_err prev_err prev_t v_burnout_capture

%% ── 1. Safety Guards & One-Time Captures ─────────────────────────────────
t_burnout = params.t_burnout;
coast_delay = params.ab_ctrl.coast_delay;

% Capture burnout velocity immediately after the motor stops
if isempty(v_burnout_capture) && t >= t_burnout + coast_delay
    v_burnout_capture = state.Vmag;
    % Print once to avoid console flooding during integration
    % fprintf('  [Airbrake] Burnout velocity captured: %.1f m/s at t=%.2f s\n', v_burnout_capture, t);
end

% Hard guards (Do not run controller during boost or while falling)
if t < (t_burnout + coast_delay)
    delta_cmd = 0;
    return;
end
if state.vel(3) > 0    
    delta_cmd = 0;
    return;
end

%% ── 2. Predict apogee altitude (4D Table Lookup) ─────────────────────────
h    = state.alt;
Vmag = state.Vmag;

if isfield(params.ab_ctrl, 'last_delta')
    current_delta_deg = params.ab_ctrl.last_delta * params.max_deflection_deg;
else
    current_delta_deg = 0; 
end

mach = Vmag / params.speed_of_sound; 

% Calculate inclination (angle from vertical)
v_horiz = norm(state.vel(1:2));
v_vert = -state.vel(3);
incl_deg = atan2d(v_horiz, v_vert);

% Clamp queries to grid bounds
h_q = max(min(h, max(params.alt_grid)), min(params.alt_grid));
m_q = max(min(mach, max(params.mach_grid)), min(params.mach_grid));
d_q = max(min(current_delta_deg, max(params.def_grid)), min(params.def_grid));
i_q = max(min(incl_deg, max(params.incl_grid)), min(params.incl_grid));

% 4D Interpolation
delta_h = interpn(params.alt_grid, params.mach_grid, params.def_grid, params.incl_grid, ...
                  params.apogee_delta_4d, ...
                  h_q, m_q, d_q, i_q, 'linear');

h_apo_pred = h + delta_h;
target_alt = params.ab_target_alt;
alt_err = h_apo_pred - target_alt;

if isempty(prev_err) || t < (t_burnout + coast_delay + 0.1)
    prev_err = alt_err;
    prev_t = t;
    int_err = 0;
end

dt = t - prev_t;
if dt > 0
    err_dot = (alt_err - prev_err)/dt;
else
    err_dot = 0;
end

%% ── 3. Controller Logic ──────────────────────────────────────────────────
ctrl = params.ab_ctrl;
type = ctrl.type;

switch lower(type)
    case 'bang_bang'
        deadband = ctrl.deadband_m;
        if h_apo_pred > target_alt + deadband
            delta_cmd = 1.0;
        elseif h_apo_pred < target_alt - deadband
            delta_cmd = 0.0;
        else
            delta_cmd = ctrl.last_delta;
        end
        
    case 'pid'
        if dt > 0
            int_err = int_err + (alt_err * dt);
            max_I_contribution = 0.5; 
            if ctrl.Ki > 0
                max_int = max_I_contribution / ctrl.Ki;
                int_err = max(-max_int, min(max_int, int_err));
            end
        end
        P = ctrl.Kp * alt_err;
        I = ctrl.Ki * int_err;
        D = ctrl.Kd * err_dot;
        delta_cmd = P + I + D;
        
    case 'open_loop'
        t_deploy_start = t_burnout + ctrl.delay_s;
        t_deploy_end   = t_deploy_start + ctrl.duration_s;
        if t >= t_deploy_start && t <= t_deploy_end
            delta_cmd = ctrl.fixed_delta;
        else
            delta_cmd = 0.0;
        end
        
    case 'lqr'
        vel_vert = -state.vel(3); 
        x_lqr    = [alt_err; vel_vert; ctrl.last_delta];
        K        = ctrl.K;
        delta_cmd = -K * x_lqr;
        
    case 'smc'
        c = params.ab_ctrl.c; 
        K_smc = params.ab_ctrl.K_smc;
        Phi = params.ab_ctrl.Phi;
        
        % Use dynamic burnout velocity, fallback to param if empty
        if ~isempty(v_burnout_capture)
            v_ref = v_burnout_capture;
        else
            v_ref = params.ab_ctrl.v_ref; 
        end
        
        v_exp = params.ab_ctrl.v_exp;
        K_smc_adaptive = K_smc * (Vmag / v_ref)^v_exp;        
        
        S = c*alt_err + err_dot;
        delta_cmd = K_smc_adaptive * tanh(S/Phi);
        
        error_cutoff = params.ab_ctrl.error_cutoff;
        if alt_err < error_cutoff 
            delta_cmd = 0; 
        end
        
    otherwise
        error('airbrakeControl: unknown type "%s".', type);
end

%% ── 4. Shadow Mode Overrides & Final Clamp ───────────────────────────────
% Clamp raw controller intent
delta_cmd = max(0, min(1, delta_cmd));

% Shadow Mode Override: If below min alt, force airbrakes closed
min_deploy_alt = 2000; % Default
if isfield(params.ab_ctrl, 'min_deploy_alt')
    min_deploy_alt = params.ab_ctrl.min_deploy_alt;
end

if state.alt < min_deploy_alt
    delta_cmd = 0; 
end

%% ── 5. Unify State Tracking ──────────────────────────────────────────────
% Always track the error derivative so the controller doesn't get shocked
% when the altitude guard lifts.
if dt > 0
    prev_err = alt_err;
    prev_t   = t;
end

end