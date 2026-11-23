function [val,isterminal,direction] = groundEvent(t, x, t_bo)
%GROUNDEVENT  ODE event that stops the coast phase at ground impact.
%  Disabled for the first 5 s after burnout so the launch itself
%  doesn't trigger it. (Was copied as a local function in every main script.)

altitude = -x(3);
if t < t_bo + 5.0
    val = 1;
else
    val = altitude;
end
isterminal = 1;
direction  = -1;
end
