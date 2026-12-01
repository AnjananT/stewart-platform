function p = sp_set_gains(p, Kp, Ki, Kd)
% SP_SET_GAINS  Set PID gains in Pi units (m/s^2 output); converts to sim units.
kg = p.ctrl.kg_mix;
p.ctrl.Kp_pi = Kp; p.ctrl.Ki_pi = Ki; p.ctrl.Kd_pi = Kd;
p.ctrl.Kp = Kp/kg; p.ctrl.Ki = Ki/kg; p.ctrl.Kd = Kd/kg;
end
