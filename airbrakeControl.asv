function delta_cmd = airbrakeControl(t, state, params)
%AIRBRAKECONTROLLER  Airbrake deployment controller.

% persistent variables (previous values to carry over)
persistent int_err prev_err prev_t

%% ── 1. Safety Guards (Only active during coast phase) ────────────────────
t_burnout  = params.t_burnout;

% Guard 1: No deployment during boost
if t < t_burnout
    delta_cmd = 0;
    return;
end

% Guard 2: No deployment during boost OR first coast_delay seconds of coast
coast_delay = params.ab_ctrl.coast_delay; % Wait coast_delay seconds after burnout before waking up
if t < (t_burnout + coast_delay)
    delta_cmd = 0;
    return;
end

% Guard 3: No deployment past apogee (falling)
if state.vel(3) > 0    % V_D > 0 means descending in NED
    delta_cmd = 0;
    return;
end

%% ── 2. Predict apogee altitude (3D Table Lookup) ─────────────────────────
h       = state.alt;
Vmag    = state.Vmag;

% Get current deflection in degrees (assuming last_delta is 0.0 to 1.0)
if isfield(params.ab_ctrl, 'last_delta')
    current_delta_deg = params.ab_ctrl.last_delta * params.max_deflection_deg;
else
    current_delta_deg = 0; % Default to 0 on first pass
end

% Clamp queries to grid bounds to prevent interpn from returning NaN
h_q = max(min(h, max(params.alt_grid)), min(params.alt_grid));
v_q = max(min(Vmag, max(params.vel_grid)), min(params.vel_grid));
% d_q = max(min(current_delta_deg, max(params.def_grid)), min(params.def_grid));

d_q = 30;
% 3D Interpolation. interpn dimensions match the Python array exactly: (alt, vel, def)
delta_h = interpn(params.alt_grid, params.vel_grid, params.def_grid, ...
                  params.apogee_delta, ...
                  h_q, v_q, d_q, 'linear');

% Predicted apogee is current altitude + aerodynamic coast height
h_apo_pred = h + delta_h;

% Error calculation
target_alt = params.ab_target_alt;
alt_err = h_apo_pred - target_alt;

if isempty(prev_err) || t < (t_burnout + coast_delay + 0.1)
    prev_err = alt_err;
    prev_t = t;
    int_err = 0;
end

dt = t - prev_t;

if(dt > 0)
    err_dot = (alt_err - prev_err)/dt;
else
    err_dot = 0;
end

%% ── 3. Controller Logic ──────────────────────────────────────────────────
ctrl = params.ab_ctrl;
type = ctrl.type;

switch lower(type)

    %% ── Bang-bang controller ─────────────────────────────────────────────
    case 'bang_bang'
        deadband = ctrl.deadband_m;
        if h_apo_pred > target_alt + deadband
            delta_cmd = 1.0;
        elseif h_apo_pred < target_alt - deadband
            delta_cmd = 0.0;
        else
            delta_cmd = ctrl.last_delta;   % hold current
        end

    %% ── Robust Variable-Step PID ─────────────────────────────────────────
    case 'pid'
        % Only update the integral and derivative if time actually moved forward
        if dt > 0
            % Integrate error
            int_err = int_err + (alt_err * dt);
            
            % Anti-windup: cap the integral term
            max_I_contribution = 0.5; 
            if ctrl.Ki > 0
                max_int = max_I_contribution / ctrl.Ki;
                int_err = max(-max_int, min(max_int, int_err));
            end

            % Differentiate error
            d_err = (alt_err - prev_err) / dt;

            % Store state for the next forward step
            prev_err = alt_err;
            prev_t = t;
        else
            % If the solver is retrying a step, hold the derivative at 0
            d_err = 0; 
        end

        % Compute final PID terms
        P = ctrl.Kp * alt_err;
        I = ctrl.Ki * int_err;
        D = ctrl.Kd * d_err;

        delta_cmd = P + I + D;

    %% ── Open-loop (fixed schedule) ───────────────────────────────────────
    case 'open_loop'
        t_deploy_start = t_burnout + ctrl.delay_s;
        t_deploy_end   = t_deploy_start + ctrl.duration_s;
        if t >= t_deploy_start && t <= t_deploy_end
            delta_cmd = ctrl.fixed_delta;
        else
            delta_cmd = 0.0;
        end

    %% ── LQR template ─────────────────────────────────────────────────────
    case 'lqr'
        vel_vert = -state.vel(3);   % positive = upward (NED: Down is +)
        x_lqr    = [alt_err; vel_vert; ctrl.last_delta];
        K        = ctrl.K;
        delta_cmd = -K * x_lqr;

    case 'smc'
        c = params.ab_ctrl.c; 
        K_smc = params.ab_ctrl.K_smc;
        Phi = params.ab_ctrl.Phi;

        % calculate sliding surface
        S = c*alt_err + err_dot;
        
        delta_cmd = K_smc*tanh(S/Phi);

        error_cutoff = params.ab_ctrl.error_cutoff;
        if(alt_err < error_cutoff) % if undershooting, // TEST WITH LARGER VALUES
            delta_cmd = 0; 
        end

        if dt > 0
            prev_err = alt_err;
            prev_t = t;
        end 

    
    otherwise
        error('airbrakeControl: unknown type "%s". Use bang_bang|pid|open_loop|lqr', type);
end

%% ── 4. Clamp output to [0, 1] ────────────────────────────────────────────
delta_cmd = max(0, min(1, delta_cmd));
end