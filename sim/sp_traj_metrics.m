function m = sp_traj_metrics(out, ref, t_eval, t_end)
% SP_TRAJ_METRICS  Trajectory error metrics over [t_eval, t_end] [m].
%   m = [track_rms track_max contour_rms contour_max track_rms_cam contour_rms_cam]
%   track   = |ball - ref(t)|            contour = distance from ball to the path
%   *_cam   = same, computed from camera samples (what hardware logs give you)
%
%   t_end is optional and defaults to the end of the run. Pass out.t_done
%   to score only the path itself: once the reference has reached its last
%   waypoint the ball just idles there, and including that idle makes the RMS
%   depend on how long the sim happened to run rather than on how well the
%   path was followed.
if nargin < 4 || isempty(t_end) || isnan(t_end), t_end = inf; end
if out.fell, m = nan(1,6); return; end
k = out.t >= t_eval & out.t <= t_end;
e_tr = sqrt(sum((out.pos(k,:) - out.ref(k,:)).^2, 2));
e_ct = sp_path_distance(out.pos(k,:), ref);

km = out.meas_t >= t_eval & out.meas_t <= t_end;
tm = out.meas_t(km);
if isfield(ref, 'gated') && ref.gated            % stateful reference: use the logged one
    rm = [interp1(out.t, out.ref(:,1), tm), interp1(out.t, out.ref(:,2), tm)];
else
    rm = zeros(numel(tm), 2);
    for i = 1:numel(tm), rm(i,:) = sp_reference(ref, tm(i)); end
end
pm = out.meas(km,:);
c_tr = sqrt(sum((pm - rm).^2, 2));
c_ct = sp_path_distance(pm, ref);

rms = @(v) sqrt(mean(v.^2));
m = [rms(e_tr) max(e_tr) rms(e_ct) max(e_ct) rms(c_tr) rms(c_ct)];
end
