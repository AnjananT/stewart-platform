function [theta, P, ok] = sp_ik(tilt, p)
% SP_IK  Inverse kinematics: plate tilt -> 3 servo crank angles.
%
%   [theta, P, ok] = sp_ik([tilt_x tilt_y], p)
%
%   tilt_x : plate slope angle in the x-z plane [rad]. Positive tilt_x makes
%            the ball roll toward +x. Same for tilt_y.
%   theta  : 1x3 crank angles [rad] in SPV4.py's convention.
%   P      : 3x3 plate joint positions (one row per leg) [m].
%   ok     : false if any leg can't reach (angle was clamped).
%
% Same model as SPV4.py: first find where the three plate joints sit (each is
% stuck in its leg's vertical plane), then solve each crank-rod leg in
% closed form. SPV4 used fsolve for the first part; this uses a small Newton
% solve with an analytic Jacobian so it doesn't need the Optimization Toolbox.

if ~isfield(p.geo, 'u')
    a = p.geo.legdir_deg*pi/180;
    p.geo.u = [cos(a(:)) sin(a(:)) zeros(3,1)];
end

% Plate normal. The plate surface is z = h - (nx*x + ny*y)/nz, so a positive
% tilt_x makes the plate lower at +x and the ball rolls toward +x.
n = [tan(tilt(1)) tan(tilt(2)) 1];
n = n / norm(n);

P = plate_pose(n, p.geo.h0, p);

theta = zeros(1,3);
ok = true;
for i = 1:3
    r = P(i,1:2) * p.geo.u(i,1:2)';   % radial coordinate in the leg plane
    z = P(i,3);
    [theta(i), oki] = leg_ik(r, z, p.geo);
    ok = ok && oki;
end
end

% -------------------------------------------------------------------------
function P = plate_pose(n, h, p)
% Find plate joints P_i = d_i*u_i + z_i*zhat such that the triangle has side
% p.geo.side, its normal is n, and its mean height is h.
s = p.geo.side;  u = p.geo.u;
a = s/sqrt(3);                                % circumradius
xy = a*u(:,1:2);
q = [a a a, (h - (n(1)*xy(:,1) + n(2)*xy(:,2))'/n(3))];   % initial guess

for it = 1:30
    [F, J] = pose_eqs(q, n, h, s, u);
    dq = -(J\F);
    q = q + dq';
    if norm(dq) < 1e-12, break; end
end
P = [q(1:3)'.*u(:,1), q(1:3)'.*u(:,2), q(4:6)'];
end

function [F, J] = pose_eqs(q, n, h, s, u)
d = q(1:3); z = q(4:6);
P = [d'.*u(:,1), d'.*u(:,2), z'];
F = zeros(6,1); J = zeros(6,6);
pairs = [1 2; 2 3; 3 1];
for k = 1:3
    i = pairs(k,1); j = pairs(k,2);
    D = P(i,:) - P(j,:);
    F(k) = D*D' - s^2;
    J(k,i)   =  2*D*u(i,:)';   J(k,j)   = -2*D*u(j,:)';
    J(k,3+i) =  2*D(3);        J(k,3+j) = -2*D(3);
end
% plate normal = n  ->  n.(P2-P1) = 0, n.(P3-P1) = 0
F(4) = n*(P(2,:)-P(1,:))';  J(4,[1 2 4 5]) = [-n*u(1,:)', n*u(2,:)', -n(3), n(3)];
F(5) = n*(P(3,:)-P(1,:))';  J(5,[1 3 4 6]) = [-n*u(1,:)', n*u(3,:)', -n(3), n(3)];
F(6) = mean(z) - h;         J(6,4:6) = 1/3;
end

function [th, ok] = leg_ik(r, z, g)
% Crank pivot at (Rbase, 0) in the leg plane, tip at (Rbase + L1 cos th, L1 sin th),
% rod of length L2 to the plate joint at (r, z).
dx = g.Rbase - r;  dz = -z;
K = (g.L2^2 - g.L1^2 - dx^2 - dz^2) / (2*g.L1);
R = hypot(dx, dz);
c = K/R;
ok = abs(c) <= 1;
c = max(-1, min(1, c));
th = atan2(dz, dx) + g.branch*acos(c);
th = atan2(sin(th), cos(th));   % wrap to (-pi, pi]
end
