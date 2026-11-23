function q = launchQuaternion(elev_deg, az_deg)
%LAUNCHQUATERNION  Initial body->NED quaternion for a rail at the given
%  elevation (above horizontal) and azimuth (CW from North), in degrees.
%  (Was copied as a local function in every main script.)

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
