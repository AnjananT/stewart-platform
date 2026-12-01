function [tilt, h, P, q] = sp_fk(theta, p, q0)
% SP_FK  Forward kinematics: 3 crank angles -> plate tilt and height.
%
%   [tilt, h, P, q] = sp_fk(theta, p)        % theta: 1x3 crank angles [rad]
%   [tilt, h, P, q] = sp_fk(theta, p, q0)    % warm start from a previous q
%
%   tilt : [tilt_x tilt_y] [rad], same convention as sp_ik
%   h    : mean plate joint height [m]
%   P    : 3x3 plate joint positions (rows)
%   q    : solver state [d1 d2 d3 z1 z2 z3]; pass back in as q0 next call
%
% Solves: each rod has length L2, and the plate triangle keeps side length
% p.geo.side, with each joint stuck in its leg's vertical plane.

g = p.geo;  u = g.u;  s = g.side;
rc = g.Rbase + g.L1*cos(theta);      % crank tip, radial coordinate
zc = g.L1*sin(theta);                 % crank tip, height

if nargin < 3 || isempty(q0)
    q = [s/sqrt(3)*[1 1 1], g.h0*[1 1 1]];
else
    q = q0;
end

pairs = [1 2; 2 3; 3 1];
for it = 1:30
    d = q(1:3); z = q(4:6);
    Pq = [d'.*u(:,1), d'.*u(:,2), z'];
    F = zeros(6,1); J = zeros(6,6);
    for i = 1:3                       % rod lengths
        F(i) = (d(i)-rc(i))^2 + (z(i)-zc(i))^2 - g.L2^2;
        J(i,i)   = 2*(d(i)-rc(i));
        J(i,3+i) = 2*(z(i)-zc(i));
    end
    for k = 1:3                       % triangle sides
        i = pairs(k,1); j = pairs(k,2);
        D = Pq(i,:) - Pq(j,:);
        F(3+k) = D*D' - s^2;
        J(3+k,i)   =  2*D*u(i,:)';  J(3+k,j)   = -2*D*u(j,:)';
        J(3+k,3+i) =  2*D(3);       J(3+k,3+j) = -2*D(3);
    end
    dq = -(J\F);
    q = q + dq';
    if norm(dq) < 1e-12, break; end
end

d = q(1:3); z = q(4:6);
P = [d'.*u(:,1), d'.*u(:,2), z'];
n = cross(P(2,:)-P(1,:), P(3,:)-P(1,:));
n = n / norm(n);
if n(3) < 0, n = -n; end
tilt = [atan2(n(1), n(3)), atan2(n(2), n(3))];
h = mean(z);
end
