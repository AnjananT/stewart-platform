%% Q11: How do we measure trajectory error, and how do we reduce it?
%
% Everything runs the Pi controller (sp_params defaults) with the ~180 ms loop
% delay, on the hardware triangle as run: A -> B -> C -> centre, corners from
% the run log, 2 s per segment, 10 mm deadband, gains 4 / 1 / 2.5 (Pi units).
% Like the Pi, each corner is held until the ball is within 15 mm for 0.3 s
% before the next segment starts (arrival gating).
%
% Error measures (both work on hardware logs too):
%   tracking error = |ball - setpoint(t)|       how far from where it should be NOW
%   contour error  = distance to the drawn path  how far off the lines
%
% Both are scored over the PATH ONLY: from t_eval to the moment the ball is
% accepted at the last waypoint (out.t_done). After that the run is just
% the ball idling inside the 10 mm deadband at the centre, and including it
% would make the reported RMS depend on T_RUN instead of on path following.
%
% Part A: the Pi's three setpoint schemes at the hardware gains
%   jump      : setpoint jumps corner to corner (I cleared on each jump)
%   constant  : slides at constant speed
%   smooth_ff : cubic smoothstep slide + acceleration feedforward
% Part B: Kp x Kd search for the smooth_ff scheme (Ki fixed), lowest contour RMS
%
% Figures: q11_paths.png, q11_error_vs_time.png, q11_gain_search.png
% Tables : q11_results.csv, q11_gain_search.csv

clear; close all;

PATH_PTS = [-0.0571 -0.0310;   % A   (from run.json)
             0.0030  0.0649;   % B
             0.0483 -0.0435;   % C
             0       0     ];  % centre (end)
SEG_T = 2; HOLD_T = 2; T_RUN = 16;    % run long enough for the gated waits
GAINS = [4 1 2.5];             % Pi units, as run on the triangle

base = sp_params();
base = sp_set_gains(base, GAINS(1), GAINS(2), GAINS(3));
base.ctrl.deadband_m = 0.010;
base.sim.x0 = PATH_PTS(1,:);
base.sim.T  = T_RUN;
t_eval = 1;
pathref = struct('type','path','points',PATH_PTS,'seg_time',SEG_T,'t_start',1,'gated',true);

%% Part A: the three schemes
cases = { 'Jump corner to corner',   'jump',     false, false, true;
          'Slide, constant speed',   'constant', false, false, false;
          'Smooth slide + FF',       'cubic',    true,  true,  false };
nC = size(cases,1); O = cell(nC,1); refs = cell(nC,1); M = zeros(nC,4); TE = zeros(nC,1);
for i = 1:nC
    r = pathref; r.profile = cases{i,2};
    q = base; q.ctrl.ff = cases{i,3}; q.ctrl.d_ref_vel = cases{i,4}; q.ctrl.i_reset_on_jump = cases{i,5};
    O{i} = sp_sim(q, r); refs{i} = r;
    TE(i) = O{i}.t_done;
    m = sp_traj_metrics(O{i}, r, t_eval, TE(i)); M(i,:) = m(1:4);
end
fprintf('\nPart A: gains %g / %g / %g (Pi units), scored over the path only\n', GAINS);
fprintf('%-24s %14s %18s %12s\n', '', 'Tracking RMS', 'Contour RMS/max', 'Path done');
for i = 1:nC
    fprintf('%-24s %10.1f mm %8.1f / %5.1f mm %9.2f s\n', cases{i,1}, 1000*M(i,1), 1000*M(i,3), 1000*M(i,4), TE(i));
end
fid = fopen('q11_results.csv','w');
fprintf(fid, 'case,tracking_rms_mm,tracking_max_mm,contour_rms_mm,contour_max_mm,path_done_s\n');
for i = 1:nC, fprintf(fid, '"%s",%.2f,%.2f,%.2f,%.2f,%.3f\n', cases{i,1}, 1000*M(i,:), TE(i)); end
fclose(fid);

sp_figure('Position',[100 100 650 650]); hold on; grid on; axis equal;
plot(1000*PATH_PTS(:,1), 1000*PATH_PTS(:,2), 'k--', 'LineWidth', 1.3);
set(gca, 'ColorOrderIndex', 1);
for i = 1:nC
    k = O{i}.t >= t_eval & O{i}.t <= TE(i);     % the scored window: the path itself
    plot(1000*O{i}.pos(k,1), 1000*O{i}.pos(k,2), 'LineWidth', 1.4);
end
lbl = {'A','B','C','Centre'};
for k = 1:4, text(1000*PATH_PTS(k,1)+4, 1000*PATH_PTS(k,2)+4, lbl{k}); end
% square, padded limits: axis equal alone clips the corner overshoots
allp = 1000*PATH_PTS;
for i = 1:nC
    k = O{i}.t >= t_eval & O{i}.t <= TE(i);
    allp = [allp; 1000*O{i}.pos(k,:)]; %#ok<AGROW>
end
c = (max(allp) + min(allp))/2; hs = 0.55*max(max(allp) - min(allp));
xlim(c(1) + [-hs hs]); ylim(c(2) + [-hs hs]);
xlabel('x [mm]'); ylabel('y [mm]');
legend(['Path'; cases(:,1)], 'Location', 'southoutside');
title('Triangle A-B-C-centre, our controller, 2 s per segment, waits at corners');
print('-dpng', '-r150', 'q11_paths.png');

% One shared y-axis across the three schemes, matched to the hardware panel, so
% the slide's two halves and the three schemes are all comparable by eye.
% The jump scheme's TRACKING error runs off the top by design: its setpoint
% teleports to the next corner, so the error is the whole segment length until
% the ball catches up. Its peak is stated in the panel title rather than hidden.
YMAX = 40;                      % [mm]; set the hardware panel to this too
sp_figure('Position',[100 100 850 700]);
for i = 1:nC
    o = O{i};
    e_tr = 1000*sqrt(sum((o.pos - o.ref).^2, 2));
    e_ct = 1000*sp_path_distance(o.pos, refs{i});
    subplot(nC,1,i); hold on; grid on;
    plot(o.t, e_tr, 'LineWidth', 1.2); plot(o.t, e_ct, 'LineWidth', 1.2);
    plot([TE(i) TE(i)], [0 YMAX], 'k--', 'LineWidth', 1.1);   % end of the scored window
    ylim([0 YMAX]); xlim([0 14]);
    pk = max(e_tr);
    if pk > YMAX
        ttl = sprintf('%s  -  tracking %.0f mm RMS (peak %.0f, off scale), contour %.1f mm RMS', ...
                      cases{i,1}, 1000*M(i,1), pk, 1000*M(i,3));
    else
        ttl = sprintf('%s  -  tracking %.1f mm RMS, contour %.1f mm RMS', ...
                      cases{i,1}, 1000*M(i,1), 1000*M(i,3));
    end
    ylabel('Error [mm]'); title(ttl);
    if i == 1, legend('Tracking', 'Contour', 'Path complete', 'Location', 'northeast'); end
end
xlabel('Time [s]');
print('-dpng', '-r150', 'q11_error_vs_time.png');

%% Part B: gain search for smooth + FF
Kp_grid = [3 4 5 6]; Kd_grid = [2 2.5 3 4];
CT = nan(numel(Kp_grid), numel(Kd_grid)); TR = CT;
r = pathref; r.profile = 'cubic';
for i = 1:numel(Kp_grid)
    for j = 1:numel(Kd_grid)
        q = sp_set_gains(base, Kp_grid(i), GAINS(2), Kd_grid(j));
        q.ctrl.ff = true; q.ctrl.d_ref_vel = true;
        o = sp_sim(q, r);
        m = sp_traj_metrics(o, r, t_eval, o.t_done);
        CT(i,j) = 1000*m(3); TR(i,j) = 1000*m(1);
    end
end
[~, k] = min(CT(:)); [ib, jb] = ind2sub(size(CT), k);
ih = find(Kp_grid == GAINS(1)); jh = find(Kd_grid == GAINS(3));
fprintf('\nPart B: smooth + FF, Kp x Kd search (Ki = %g)\n', GAINS(2));
fprintf('Best:     Kp %.1f, Kd %.1f -> contour RMS %.1f mm, tracking RMS %.1f mm\n', ...
        Kp_grid(ib), Kd_grid(jb), CT(ib,jb), TR(ib,jb));
fprintf('Hardware: Kp %.1f, Kd %.1f -> contour RMS %.1f mm, tracking RMS %.1f mm\n', ...
        GAINS(1), GAINS(3), CT(ih,jh), TR(ih,jh));
fid = fopen('q11_gain_search.csv','w');
fprintf(fid, 'Kp_pi,Ki_pi,Kd_pi,contour_rms_mm,tracking_rms_mm\n');
for i = 1:numel(Kp_grid)
    for j = 1:numel(Kd_grid)
        fprintf(fid, '%.2f,%.2f,%.2f,%.2f,%.2f\n', Kp_grid(i), GAINS(2), Kd_grid(j), CT(i,j), TR(i,j));
    end
end
fclose(fid);

sp_figure('Position',[100 100 1000 400]);
Mx = {CT, TR}; ttl = {'Contour RMS [mm]', 'Tracking RMS [mm]'};
for s = 1:2
    subplot(1,2,s); imagesc(1:numel(Kd_grid), 1:numel(Kp_grid), Mx{s}); axis xy; colorbar; hold on;
    plot(jb, ib, 'wp', 'MarkerSize', 14, 'MarkerFaceColor', 'w');
    plot(jh, ih, 'ko', 'MarkerSize', 10, 'LineWidth', 2);
    set(gca, 'XTick', 1:numel(Kd_grid), 'XTickLabel', Kd_grid, 'YTick', 1:numel(Kp_grid), 'YTickLabel', Kp_grid);
    xlabel('K_d'); ylabel('K_p'); title(ttl{s});
end
print('-dpng', '-r150', 'q11_gain_search.png');
