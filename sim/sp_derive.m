function p = sp_derive(p)
% SP_DERIVE  Fill in values that depend on the editable parameters.
%   Called by sp_params and again at the start of sp_sim, so you can change
%   geometry fields after sp_params() without things going stale.

a = p.geo.legdir_deg*pi/180;
p.geo.u = [cos(a(:)) sin(a(:)) zeros(3,1)];   % unit radial direction per leg (rows)

% Crank angle for a level plate (the servo zero reference)
p.geo.theta_level = sp_ik([0 0], p);
end
