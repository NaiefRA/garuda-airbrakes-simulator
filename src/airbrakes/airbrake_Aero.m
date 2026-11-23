function [delta_CD, Fdrag_ab] = airbrake_Aero(delta, Mach, q_dyn, params)
%  INPUT:
%    delta       — deployment fraction [0=0 deg, 1=60 deg]
%    Mach        — current Mach number [-]
%  OUTPUT:
%    delta_CD    — incremental drag coefficient on reference area [-]
%    Fdrag_ab    — airbrake drag force in body frame [3x1 N]

    if isfield(params, 'ab_aero_interp')
        % Clamp Mach to >= 0.4 and <= 0.85 
        M_query = max(0.4, min(0.85, Mach));
        
        % Clamp deployment to [0, 1]
        d_query = max(0.0, min(1.0, delta));
        
        delta_CD = params.ab_aero_interp(M_query, d_query);
    else
        delta_CD = 0;
    end
    
    % Force calculation (opposing motion along axial -x)
    F_ab_mag = delta_CD * q_dyn * params.Aref;
    Fdrag_ab = [-F_ab_mag; 0; 0];
end