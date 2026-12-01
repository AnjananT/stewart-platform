%% Q2: Why does the ball overshoot the centre, and which gains minimise it?
%
% Everything runs the Pi controller (sp_params defaults: P cap and integral
% gating at 35 mm, 0.15 m/s^2 integral clamp, 4 Hz D filter, ~1.75 deg tilt
% range) with the ~180 ms loop delay. Gains are in Pi units.
%
% Test (as on hardware): ball released 85 mm from centre, target = centre.
%
% Part A: Kd sweep at the hardware Kp/Ki: 2nd-order prediction, ideal sim
%         (no delay/noise), realistic sim, and the hardware trials.
% Part B: Kp x Kd search for the best gains for this controller:
%         lowest overshoot among gains that settle (within 5 mm) in <= 3 s.
%
% Figures: q2_overshoot_vs_kd.png, q2_gain_search.png
% Tables : q2_results.csv, q2_gain_search.csv

clear; close all;

R0 = 0.085;                          % release distance [m]
TOL = 0.005;                         % settled = within 5 mm
ref = struct('type','step','pos0',[R0 0],'pos1',[0 0],'t_step',0);
base = sp_params(); base.sim.T = 8; base.sim.x0 = [R0 0];
KP = base.ctrl.Kp_pi; KI = base.ctrl.Ki_pi;      % hardware gains (4, 1)

% Hardware trials from the Pi logs: Kd, mean, min, max overshoot [%], trials
HW = [2.5 17.0 1.6 39.0 10;
      3.0 15.6 0.0 33.7 11];

%% Part A: Kd sweep at the hardware Kp, Ki
Kd_list = [1.5 2 2.5 3 4 5 6];
A = zeros(numel(Kd_list), 5);        % Kd, predicted, ideal, real, real settle
for i = 1:numel(Kd_list)
    kd = Kd_list(i);
    zeta = kd/(2*sqrt(KP));           % Pi units: x'' + Kd x' + Kp x = 0
    if zeta < 1, os_pred = 100*exp(-pi*zeta/sqrt(1-zeta^2)); else, os_pred = 0; end
    p = sp_set_gains(base, KP, KI, kd);
    pI = p; pI.sim.model = 'ideal'; pI.cam.fps = 1000; pI.cam.latency = 0; pI.cam.noise = 0;
    osI = sp_step_metrics(sp_sim(pI, ref), R0, 0, TOL);
    [osR, tsR] = sp_step_metrics(sp_sim(p, ref), R0, 0, TOL);
    A(i,:) = [kd os_pred osI osR tsR];
end
fprintf('\nPart A: Kp %.1f, Ki %.1f (Pi units)\n', KP, KI);
fprintf('%5s | %10s %10s %10s %12s\n', 'Kd', 'Predicted', 'Ideal', 'Real', 'Real settle');
fprintf('%5.1f | %9.1f%% %9.1f%% %9.1f%% %10.2f s\n', A');
fid = fopen('q2_results.csv','w');
fprintf(fid, 'Kd_pi,overshoot_predicted_pct,overshoot_ideal_pct,overshoot_real_pct,settling_real_s\n');
fprintf(fid, '%.2f,%.2f,%.2f,%.2f,%.3f\n', A'); fclose(fid);

sp_figure('Position',[100 100 750 450]); hold on; grid on;
plot(A(:,1), A(:,2), 'k--', 'LineWidth', 1.3);
set(gca, 'ColorOrderIndex', 1);
plot(A(:,1), A(:,3), 'o-', 'LineWidth', 1.6);
plot(A(:,1), A(:,4), 's-', 'LineWidth', 1.6);
h = errorbar(HW(:,1), HW(:,2), HW(:,2)-HW(:,3), HW(:,4)-HW(:,2), 'kd');
try, set(h, 'MarkerFaceColor', 'k', 'LineWidth', 1.3); catch, end
xlabel('K_d [(m/s^2)/(m/s)]'); ylabel('Overshoot [%]'); xlim([1 6.5]);
legend('2nd-order prediction', 'Ideal sim (no delay)', 'Realistic sim (delay, noise, servos)', ...
       'Hardware (mean, min-max)', 'Location', 'northeast');
title(sprintf('Overshoot vs K_d, our controller (K_p = %g, K_i = %g)', KP, KI));
print('-dpng', '-r150', 'q2_overshoot_vs_kd.png');

%% Part B: search Kp x Kd for this controller (Ki fixed at the hardware value)
Kp_grid = [2 3 4 5 6 8];
Kd_grid = [1.5 2 2.5 3 4 5];
OS = nan(numel(Kp_grid), numel(Kd_grid)); TS = OS;
for i = 1:numel(Kp_grid)
    for j = 1:numel(Kd_grid)
        p = sp_set_gains(base, Kp_grid(i), KI, Kd_grid(j));
        [OS(i,j), TS(i,j)] = sp_step_metrics(sp_sim(p, ref), R0, 0, TOL);
    end
end
% Q2 is about overshoot, so pick the LOWEST OVERSHOOT among gains that still
% settle within TS_MAX. (Settling time alone is noisy: it jumps when the ball
% hovers near the 5 mm band, and it can crown an isolated cell whose
% neighbours all fail.) Differences under ~1% are within run-to-run noise.
TS_MAX = 3;                                      % [s]
ok = TS <= TS_MAX & ~isnan(TS);
cost = OS; cost(~ok) = Inf;
[~, k] = min(cost(:)); [ib, jb] = ind2sub(size(cost), k);
ih = find(Kp_grid == KP); jh = find(Kd_grid == 3);

fprintf('\nPart B: Kp x Kd search (Ki = %.1f)\n', KI);
fprintf('Best (lowest overshoot, settles within %g s): Kp %.1f, Kd %.1f -> %.1f%%, %.2f s\n', ...
        TS_MAX, Kp_grid(ib), Kd_grid(jb), OS(ib,jb), TS(ib,jb));
fprintf('Hardware: Kp %.1f, Kd %.1f -> overshoot %.1f%%, settles in %.2f s\n', ...
        KP, 3, OS(ih,jh), TS(ih,jh));

fid = fopen('q2_gain_search.csv','w');
fprintf(fid, 'Kp_pi,Ki_pi,Kd_pi,overshoot_pct,settling_s\n');
for i = 1:numel(Kp_grid)
    for j = 1:numel(Kd_grid)
        fprintf(fid, '%.2f,%.2f,%.2f,%.2f,%.3f\n', Kp_grid(i), KI, Kd_grid(j), OS(i,j), TS(i,j));
    end
end
fclose(fid);

sp_figure('Position',[100 100 1000 400]);
nI = numel(Kp_grid); nJ = numel(Kd_grid);
TSp = TS; TSp(isnan(TSp)) = max(TS(:)) * 1.2;
M = {OS, TSp}; ttl = {'Overshoot [%]', 'Settling time to 5 mm [s] (top = never)'};
for s = 1:2
    subplot(1,2,s); imagesc(1:nJ, 1:nI, M{s}); axis xy; colorbar; hold on;
    plot(jb, ib, 'wp', 'MarkerSize', 14, 'MarkerFaceColor', 'w');      % best
    plot(find(Kd_grid == 3), ih, 'ko', 'MarkerSize', 10, 'LineWidth', 2);  % hardware
    set(gca, 'XTick', 1:nJ, 'XTickLabel', Kd_grid, 'YTick', 1:nI, 'YTickLabel', Kp_grid);
    xlabel('K_d'); ylabel('K_p'); title(ttl{s});
end
print('-dpng', '-r150', 'q2_gain_search.png');

%% Step response at the hardware gains: ideal vs realistic
% The old version of this figure also drew a "real sim + 15 mm integral window"
% curve. That is obsolete: the Pi already gates the integral at 35 mm
% (APPROACH_ERROR_M), which sp_params now models by default, so the window is
% not a change we would make.
pS  = sp_set_gains(base, KP, KI, base.ctrl.Kd_pi);
pSI = pS; pSI.sim.model = 'ideal'; pSI.cam.fps = 1000; pSI.cam.latency = 0; pSI.cam.noise = 0;
oI = sp_sim(pSI, ref); oR = sp_sim(pS, ref);
sp_figure('Position',[100 100 750 450]); hold on; grid on;
plot(oI.t, 1000*oI.pos(:,1), 'LineWidth', 1.6);
plot(oR.t, 1000*oR.pos(:,1), 'LineWidth', 1.6);
plot([0 pS.sim.T], [0 0], 'k--');
xlabel('Time [s]'); ylabel('Ball x [mm]');
legend('Ideal sim (no delay)', 'Realistic sim (delay, noise, servos)', 'Target');
title(sprintf('Step response: %.0f mm to centre  (K_p %g / K_i %g / K_d %g, Pi units)', ...
    1000*R0, KP, KI, pS.ctrl.Kd_pi));
print('-dpng', '-r150', 'q2_step_response.png');
