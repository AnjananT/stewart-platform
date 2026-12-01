function sp_plot_pose(tilt_deg, p)
% SP_PLOT_POSE  3D drawing of the platform at a given tilt, from the IK.
%
%   sp_plot_pose([tilt_x tilt_y], p)     tilt in degrees
%
% Draws: servo shafts (base triangle), servo links, arm links, ball joints
% (joint triangle), the plate outline, and the FK check in the title.
if nargin < 2, p = sp_params(); end
p = sp_derive(p);
g = p.geo; u = g.u;
tilt = tilt_deg*pi/180;

[th, P] = sp_ik(tilt, p);
tilt_fk = sp_fk(th, p);

S = zeros(3,3); E = zeros(3,3);
for i = 1:3
    S(i,:) = g.Rbase*u(i,:);                                   % servo shaft
    E(i,:) = (g.Rbase + g.L1*cos(th(i)))*u(i,:) + [0 0 g.L1*sin(th(i))];  % elbow
end

mm = 1000; hold on; grid on; axis equal; view(-35, 22);
tri = @(X, c) fill3(mm*X(:,1), mm*X(:,2), mm*X(:,3), c, 'FaceAlpha', 0.35, 'EdgeColor', c);
tri(S, [0.3 0.3 0.9]);                                          % base triangle
tri(P, [0.9 0.3 0.3]);                                          % joint triangle
for i = 1:3
    plot3(mm*[S(i,1) E(i,1)], mm*[S(i,2) E(i,2)], mm*[S(i,3) E(i,3)], 'c-', 'LineWidth', 3);   % servo link
    plot3(mm*[E(i,1) P(i,1)], mm*[E(i,2) P(i,2)], mm*[E(i,3) P(i,3)], 'k-', 'LineWidth', 2);   % arm link
    plot3(mm*S(i,1), mm*S(i,2), mm*S(i,3), 'bo', 'MarkerFaceColor', 'b');
    plot3(mm*E(i,1), mm*E(i,2), mm*E(i,3), 'ko', 'MarkerFaceColor', 'w');
    plot3(mm*P(i,1), mm*P(i,2), mm*P(i,3), 'ro', 'MarkerFaceColor', 'r');
    text(mm*S(i,1), mm*S(i,2), mm*S(i,3) - 12, sprintf('CH%d', i-1), 'HorizontalAlignment', 'center');
end

% plate outline: 150 mm radius disc, 17.5 mm above the ball centres (from CAD)
n = cross(P(2,:)-P(1,:), P(3,:)-P(1,:)); n = n/norm(n); if n(3) < 0, n = -n; end
c = mean(P,1) + 0.0175*n;
a1 = cross(n, [0 1 0]); a1 = a1/norm(a1); a2 = cross(n, a1);
ang = linspace(0, 2*pi, 100)';
D = c + 0.150*(cos(ang)*a1 + sin(ang)*a2);
plot3(mm*D(:,1), mm*D(:,2), mm*D(:,3), '-', 'Color', [0.5 0.5 0.5]);
plot3(mm*c(1), mm*c(2), mm*c(3), 'k+', 'MarkerSize', 10);

xlabel('x [mm] (camera right)'); ylabel('y [mm] (camera up)'); zlabel('z [mm] above servo shafts');
title(sprintf('Tilt (%.0f, %.0f) deg | servo links %s deg | FK check (%.2f, %.2f) deg', ...
    tilt_deg(1), tilt_deg(2), mat2str(round(th*180/pi*10)/10), tilt_fk*180/pi));
end
