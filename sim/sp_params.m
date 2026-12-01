function p = sp_params()
% SP_PARAMS  Default parameters for the MTE 380 Stewart platform simulation.
%
%   p = sp_params();   then override fields before calling sp_sim.
%
% Units: metres, seconds, radians unless a name says _deg.
%
% The controller block below is a copy of the Pi controller (pid.py +
% balance.py), so every script simulates the controller that actually runs.

%% Geometry: 3 legs, each a servo crank (L1) + rod (L2) to a ball joint on the
%  plate. Each plate joint moves in the vertical plane through its servo
%  (same model as SPV4.py / Bedi's slides).
%  All values from the course CAD (FullAssem.SLDASM, plate level):
%    servo shaft  50.26 mm out, 42.85 mm up    elbow  123.58 mm out, 74.86 mm up
%    ball centre 140.00 mm out, 167.41 mm up   plate underside at 181.91 mm
p.geo.side    = 0.140*sqrt(3); % ball centres at 140 mm radius -> side 242.5 mm
p.geo.Rbase   = 0.05026;       % servo shaft axis, horizontal distance from centre
p.geo.L1      = 0.080;         % ServoLink: shaft -> elbow bearing
p.geo.L2      = 0.09399;       % Arm Link 2 + connector: elbow -> ball centre
p.geo.h0      = 0.12456;       % ball centre height above servo shaft axis
p.geo.legdir_deg = [172 52 -68]; % leg azimuth in CAMERA frame (x right, y up),
                                  %  servo-channel order: CH0 = leg A (tag 45, left),
                                  %  CH1 = leg B (tag 27, upper right),
                                  %  CH2 = leg C (tag 33, lower right). From a camera
                                  %  screenshot, +/- ~3 deg. Mapping pending live check.
p.geo.branch  = +1;            % crank points outward, 23.6 deg above horizontal at level

%% Servos (MG995 through PCA9685)
p.servo.sign      = [1 1 1];      % +1 if a bigger command raises that crank
p.servo.cmd_level = [90 90 90];   % command [deg] that levels the plate (your calibration)
p.servo.cmd_min   = 0;            % command limits [deg]
p.servo.cmd_max   = 180;
p.servo.tau       = 0.03;         % first-order response lag [s]
p.servo.rate      = 300*pi/180;   % max speed [rad/s] (~0.2 s/60 deg at 4.8 V)
p.servo.quant_deg = 0.44;         % command resolution [deg] (12-bit PCA9685 @ 50 Hz,
                                  %  ~11 us/deg servo). Set 0 to disable.
p.servo.cal_err_deg = [0 0 0];    % TRUE horn offset per leg vs what the code
                                  %  believes is level [deg]. Left at zero; set it to
                                  %  study sensitivity to servo mis-calibration.

%% Ball
p.ball.k       = 3/5;        % thin-shell ball (ping pong) rolling factor
p.ball.g       = 9.81;
p.ball.damping = 0.0;        % optional viscous rolling loss [1/s]
p.ball.r_max   = 0.13;       % CAD: 300 mm plate (R 150) minus margin [m]

%% Camera / vision pipeline
p.cam.fps     = 30;          % measured: 30.0 fps over 240 frames @ 960x720
p.cam.latency = 0.150;       % SENSING-BRANCH delay only -- NOT the end-to-end figure.
                             %  Servo dynamics (servo.tau, rate limit) are modelled
                             %  separately below and add ~30 ms more, so the loop total
                             %  is ~180 ms. Fitted as the value that makes the sim
                             %  reproduce the logged hardware triangle runs (~4.5 frames).
                             %  Only 42.5 ms of it was timed on the vision pipeline; the
                             %  rest is believed to be V4L2 capture buffering
                             %  (cv2.CAP_PROP_BUFFERSIZE). Set 0.045 to recover the old
                             %  optimistic model.
p.cam.noise   = 0.001;       % position noise, std dev [m]

%% Controller: a copy of the Pi controller (pid.py + balance.py)
%  Gains are set in Pi units (m/s^2 of ball acceleration) and converted to the
%  sim's tilt units with kg_mix. Output = plate tilt [rad].
p.ctrl.kg_mix   = 3/5*9.81;   % k*g the Pi mixer uses for accel <-> tilt (confirmed 3/5 g)
p.ctrl.Kp_pi    = 4.0;        % gains as run on the hardware (Pi units)
p.ctrl.Ki_pi    = 1.0;
p.ctrl.Kd_pi    = 3.0;
p.ctrl.Kp       = p.ctrl.Kp_pi / p.ctrl.kg_mix;   % sim units [rad/m]
p.ctrl.Ki       = p.ctrl.Ki_pi / p.ctrl.kg_mix;   % [rad/(m s)]
p.ctrl.Kd       = p.ctrl.Kd_pi / p.ctrl.kg_mix;   % [rad s/m]
p.ctrl.d_on     = 'measurement';  % D on measured velocity (+ reference velocity), like pid.py
p.ctrl.d_fc     = 4;          % derivative low-pass cutoff [Hz] (cutoff_hz)
p.ctrl.approach_m = 0.035;    % APPROACH_ERROR_M: P push capped at Kp*35 mm when farther away;
                              %  integral only runs within 35 mm of the target
p.ctrl.deadband_m = 0;        % radial deadband on P (triangle runs use 0.010)
p.ctrl.i_window = 0;          % (integral gating is handled by approach_m)
p.ctrl.i_limit  = 0.15/p.ctrl.kg_mix;   % i_limit = 0.15 m/s^2
p.ctrl.sat_vector = true;     % both axes scaled together at the leg limit; no integrating while saturated
p.ctrl.tilt_max = 0.18/p.ctrl.kg_mix;   % ~0.15-0.21 m/s^2 reachable at pulse_us = 60
p.ctrl.ff       = false;      % acceleration feedforward (on for the 'smooth_ff' scheme)

%% Simulation
p.sim.dt    = 1e-3;          % integration step [s]
p.sim.T     = 6;             % duration [s]
p.sim.x0    = [0.08 0];      % initial ball position [m]
p.sim.v0    = [0 0];
p.sim.model = 'ik';          % 'ideal' | 'ik'  (actuator model)
p.sim.seed  = 1;             % RNG seed for repeatable noise

%% Derived values (recomputed by sp_sim, so editing geometry is safe)
p = sp_derive(p);
end
