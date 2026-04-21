function [t_all, X_all] = runFlight(params)
%RUNFLIGHT Executes the 6-DOF rocket simulation given a params struct.

%% ── 1. INITIAL CONDITIONS ──────────────────────────────────────────────
pos0          = [0; 0; 0];
vel0_NED      = [0; 0; 0];
elevation_deg = 84;     
azimuth_deg   = 0;      
omega0        = [0.1; 0; 0];
delta0        = 0;

q0_vec = launchQuaternion(elevation_deg, azimuth_deg);

if params.ab_enable
    x0 = [pos0; vel0_NED; q0_vec; omega0; delta0];
else
    x0 = [pos0; vel0_NED; q0_vec; omega0];
end

%% ── 2. PHASE 1: BOOST ──────────────────────────────────────────────────
opts_boost = odeset('RelTol',1e-5, 'AbsTol',1e-6, 'MaxStep',0.02, 'InitialStep',0.001);
[t_b, X_b] = ode23(@(t,x) rocketEOM(t,x,params), [0, params.t_burnout], x0, opts_boost);

%% ── 3. STATE HANDOFF ───────────────────────────────────────────────────
x_bo       = X_b(end,:)';
x_bo(7:10) = x_bo(7:10) / norm(x_bo(7:10)); % Normalize quaternion

%% ── 4. PHASE 2: COAST ──────────────────────────────────────────────────
absTol_coast = [0.01; 0.01; 0.01; 0.001; 0.001; 0.001; 1e-6; 1e-6; 1e-6; 1e-6; 1e-4; 1e-4; 1e-4];
if params.ab_enable
    absTol_coast = [absTol_coast; 1e-3];
end

opts_coast = odeset('RelTol',1e-4, 'AbsTol',absTol_coast, ...
    'MaxStep',params.ab_dt, 'InitialStep',0.01, ...
    'Events', @(t,x) groundEvent(t,x,params.t_burnout));

[t_c, X_c] = ode23(@(t,x) rocketEOM(t,x,params), [params.t_burnout, params.t_burnout+400], x_bo, opts_coast);

%% ── 5. MERGE DATA ──────────────────────────────────────────────────────
t_all = [t_b;  t_c(2:end)  ];
X_all = [X_b;  X_c(2:end,:)];

end

%% ── LOCAL FUNCTIONS ─────────────────────────────────────────────────────
function q = launchQuaternion(elev_deg, az_deg)
elev    = deg2rad(elev_deg);
az      = deg2rad(az_deg);
noseNED = [cos(elev)*cos(az); cos(elev)*sin(az); -sin(elev)];
ref     = [1;0;0];
ax      = cross(ref, noseNED);
sinA    = norm(ax);  cosA = dot(ref, noseNED);
if sinA < 1e-10
    if cosA > 0;  q=[1;0;0;0];  else;  q=[0;0;1;0];  end
else
    angle = atan2(sinA, cosA);
    q = [cos(angle/2); sin(angle/2)*ax/sinA];
end
q = q/norm(q);
end

function [val,isterminal,direction] = groundEvent(t, x, t_bo)
altitude = -x(3);
if t < t_bo + 5.0
    val = 1;
else
    val = altitude;
end
isterminal = 1;
direction  = -1;
end