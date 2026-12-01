function cmd = sp_theta2cmd(theta, p)
% SP_THETA2CMD  Crank angles [rad] -> servo commands [deg] (what you'd send the Mega).
cmd = p.servo.cmd_level + p.servo.sign .* (theta - p.geo.theta_level) * 180/pi;
end
