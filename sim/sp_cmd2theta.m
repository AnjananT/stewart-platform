function theta = sp_cmd2theta(cmd, p, include_cal_err)
% SP_CMD2THETA  Servo commands [deg] -> crank angles [rad].
%   With include_cal_err = true, returns the TRUE crank angle, including the
%   per-leg calibration error p.servo.cal_err_deg (the code doesn't know it).
if nargin < 3, include_cal_err = false; end
dth = p.servo.sign .* (cmd - p.servo.cmd_level);
if include_cal_err
    dth = dth + p.servo.cal_err_deg;
end
theta = p.geo.theta_level + dth*pi/180;
end
