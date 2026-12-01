function [os, ts] = sp_step_metrics(out, x0, t_step, tol)
% SP_STEP_METRICS  Overshoot [%] and settling time [s] for a move from
% [x0 0] to the centre starting at t_step.
after = out.t >= t_step;
x = out.pos(after,1); t = out.t(after);
os = max(0, -min(x)) / x0 * 100;              % went past centre, as % of the move
err = sqrt(sum(out.pos(after,:).^2, 2));
last_out = find(err > tol, 1, 'last');
if isempty(last_out), ts = 0;
elseif last_out == numel(err), ts = NaN;      % never settled
else, ts = t(last_out) - t_step;
end
if out.fell, os = NaN; ts = NaN; end
end
