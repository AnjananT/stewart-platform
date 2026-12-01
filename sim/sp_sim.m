function out = sp_sim(p, ref)
% SP_SIM  Closed-loop simulation: ball on the 3-servo Stewart platform.
%
%   out = sp_sim(p, ref)
%
% Loop (per axis PID, runs once per camera frame):
%   camera frame (sampled, delayed, noisy) -> PID -> tilt command
%     -> actuator model -> actual plate tilt -> ball dynamics
%
% Actuator models (p.sim.model):
%   'ideal'  : plate tilt = command instantly
%   'ik'     : tilt cmd -> IK -> servo commands (quantised, clamped)
%              -> each servo: lag + rate limit + calibration error
%              -> FK -> actual tilt          (this is the realistic one)
%
% Ball: a = k*g*nz*[nx ny] - damping*v, with n the plate normal.
%
% out fields: t, pos, vel, ref, tilt_cmd, tilt_act, theta, cmd,
%             meas_t, meas, fell, t_fell, p, ref_def

p = sp_derive(p);
dt = p.sim.dt;
N  = round(p.sim.T/dt) + 1;
t  = (0:N-1)'*dt;
rand('seed', p.sim.seed); randn('seed', p.sim.seed); %#ok<RAND>

% --- logs
L.pos = zeros(N,2); L.vel = zeros(N,2); L.ref = zeros(N,2);
L.tilt_cmd = zeros(N,2); L.tilt_act = zeros(N,2);
L.theta = zeros(N,3); L.cmd = zeros(N,3);
Mmax = ceil(p.sim.T*p.cam.fps) + 5;
L.meas_t = nan(Mmax,1); L.meas = nan(Mmax,2); m = 0;

% --- states
pos = p.sim.x0(:)'; vel = p.sim.v0(:)';
tilt_cmd = [0 0]; tilt_act = [0 0];
cmd = p.servo.cmd_level;
theta_tgt = sp_cmd2theta(cmd, p, true);
theta_act = theta_tgt;
qfk = [];
if strcmp(p.sim.model, 'ik')
    [tilt_act, ~, ~, qfk] = sp_fk(theta_act, p);   % calibration error tilts the "level" plate
end

% --- controller states
integ = [0 0]; dfilt = [0 0]; prev_meas = []; prev_err = []; t_prev_ctrl = [];

% --- arrival-gated waypoints (Pi TriangleRun): ref.type = 'path' with ref.gated = true
gated = isfield(ref, 'gated') && ref.gated;
if gated
    G.src = ref.points(1,:); G.k = 2; G.start = ref.t_start; G.arrived = []; G.done = false;
    G.arrive_m = 0.015; G.dwell_s = 0.30;
    if isfield(ref, 'arrive_m'), G.arrive_m = ref.arrive_m; end
    if isfield(ref, 'dwell_s'),  G.dwell_s  = ref.dwell_s;  end
    rp_hold = ref.points(1,:);
end

% --- camera
Tc = 1/p.cam.fps;
next_cap = 0;
queue = zeros(0,3);          % rows: [t_available, x, y]

fell = false; t_fell = NaN; kend = N;
t_done = NaN;            % when the reference reaches its final waypoint
kg = p.ball.k * p.ball.g;

for k = 1:N
    tk = t(k);

    % ---------- camera capture
    if tk >= next_cap - 1e-12
        meas = pos + p.cam.noise*randn(1,2);
        queue(end+1,:) = [tk + p.cam.latency, meas]; %#ok<AGROW>
        next_cap = next_cap + Tc;
    end

    % ---------- controller runs when a frame arrives
    while ~isempty(queue) && queue(1,1) <= tk + 1e-12
        meas = queue(1,2:3); queue(1,:) = [];
        m = m + 1; L.meas_t(m) = tk; L.meas(m,:) = meas;

        if gated
            [rp, rv, ra, G] = gated_reference(ref, G, tk, meas);
            rp_hold = rp;
            if G.done && isnan(t_done), t_done = tk; end
        else
            [rp, rv, ra] = sp_reference(ref, tk);
        end
        if isfield(p.ctrl,'d_ref_vel') && ~p.ctrl.d_ref_vel
            rv = [0 0];                            % Pi 'jump'/'constant' schemes: no ref velocity in D
        end
        if isfield(p.ctrl,'i_reset_on_jump') && p.ctrl.i_reset_on_jump && ...
                exist('rp_prev','var') && norm(rp - rp_prev) > 0.001
            integ = [0 0];                         % pid.py clears I on a discrete setpoint change
        end
        rp_prev = rp;
        e = rp - meas;
        if isempty(t_prev_ctrl), dtc = Tc; else, dtc = max(tk - t_prev_ctrl, 1e-6); end

        % derivative (filtered)
        if isempty(prev_meas)
            draw = [0 0];
        elseif strcmp(p.ctrl.d_on, 'error')
            draw = (e - prev_err)/dtc;
        else
            draw = rv - (meas - prev_meas)/dtc;   % uses ref velocity, no kick on steps
        end
        alpha = dtc / (dtc + 1/(2*pi*p.ctrl.d_fc));
        dfilt = dfilt + alpha*(draw - dfilt);

        % hardware-controller features (all off by default):
        %  approach_m : P push capped at Kp*approach_m when the ball is far away
        %  deadband_m : P acts on (|e| - deadband) radially
        enorm = norm(e); s_app = 1; s_db = 1;
        if isfield(p.ctrl,'approach_m') && p.ctrl.approach_m > 0
            s_app = p.ctrl.approach_m / max(p.ctrl.approach_m, enorm);
        end
        if isfield(p.ctrl,'deadband_m') && p.ctrl.deadband_m > 0
            if enorm > 0, s_db = max(0, enorm - p.ctrl.deadband_m)/enorm; else, s_db = 0; end
        end
        u_noI = p.ctrl.Kp*e*s_app*s_db + p.ctrl.Kd*dfilt;
        if p.ctrl.ff
            u_noI = u_noI + atan(ra/kg);            % tilt that gives the ref acceleration
        end

        % integral with clamping anti-windup
        integ_new = integ + p.ctrl.Ki*e*dtc;
        if isfield(p.ctrl, 'i_window') && p.ctrl.i_window > 0
            far = abs(e) > p.ctrl.i_window;      % only integrate near the target
            integ_new(far) = integ(far);
        end
        if isfield(p.ctrl,'approach_m') && p.ctrl.approach_m > 0 && ...
                (s_app < 1 || (isfield(p.ctrl,'deadband_m') && enorm <= p.ctrl.deadband_m))
            integ_new = integ;                    % hardware: integrate only near the target
        end
        integ_new = max(-p.ctrl.i_limit, min(p.ctrl.i_limit, integ_new));
        u_try = u_noI + integ_new;
        if isfield(p.ctrl,'sat_vector') && p.ctrl.sat_vector
            % hardware: scale both axes together at the limit, no integrating while saturated
            if norm(u_try) <= p.ctrl.tilt_max, integ = integ_new; end
            u = u_noI + integ;
            if norm(u) > p.ctrl.tilt_max, u = u * p.ctrl.tilt_max / norm(u); end
            tilt_cmd = u;
        else
            sat = abs(u_try) > p.ctrl.tilt_max & sign(u_try) == sign(e);
            integ(~sat) = integ_new(~sat);
            tilt_cmd = max(-p.ctrl.tilt_max, min(p.ctrl.tilt_max, u_noI + integ));
        end

        if strcmp(p.sim.model, 'ik')
            th = sp_ik(tilt_cmd, p);
            cmd = sp_theta2cmd(th, p);
            if p.servo.quant_deg > 0
                cmd = round(cmd/p.servo.quant_deg)*p.servo.quant_deg;
            end
            cmd = max(p.servo.cmd_min, min(p.servo.cmd_max, cmd));
            theta_tgt = sp_cmd2theta(cmd, p, true);
        end

        prev_meas = meas; prev_err = e; t_prev_ctrl = tk;
    end

    % ---------- actuator
    switch p.sim.model
        case 'ideal'
            tilt_act = tilt_cmd;
        case 'ik'
            r = (theta_tgt - theta_act)/p.servo.tau;
            r = max(-p.servo.rate, min(p.servo.rate, r));
            theta_act = theta_act + r*dt;
            [tilt_act, ~, ~, qfk] = sp_fk(theta_act, p, qfk);
        otherwise
            error('Unknown p.sim.model "%s"', p.sim.model);
    end

    % ---------- log (state at tk)
    L.pos(k,:) = pos; L.vel(k,:) = vel;
    if gated, L.ref(k,:) = rp_hold; else, L.ref(k,:) = sp_reference(ref, tk); end
    L.tilt_cmd(k,:) = tilt_cmd; L.tilt_act(k,:) = tilt_act;
    L.theta(k,:) = theta_act; L.cmd(k,:) = cmd;

    % ---------- ball dynamics (semi-implicit Euler)
    n = [tan(tilt_act) 1]; n = n/norm(n);
    acc = kg*n(3)*n(1:2) - p.ball.damping*vel;
    vel = vel + acc*dt;
    pos = pos + vel*dt;

    if norm(pos) > p.ball.r_max
        fell = true; t_fell = tk; kend = k;
        break;
    end
end

idx = 1:kend;
out.t = t(idx); out.pos = L.pos(idx,:); out.vel = L.vel(idx,:);
out.ref = L.ref(idx,:); out.tilt_cmd = L.tilt_cmd(idx,:);
out.tilt_act = L.tilt_act(idx,:); out.theta = L.theta(idx,:); out.cmd = L.cmd(idx,:);
out.meas_t = L.meas_t(1:m); out.meas = L.meas(1:m,:);
out.fell = fell; out.t_fell = t_fell;
% When the reference finished the path. For a gated run this is the moment the
% ball was accepted at the last waypoint; for an ungated 'path' it is fixed by
% the schedule. NaN for refs with no natural end (hold/step/circle/triangle),
% and for a gated run that never finished. Use it to stop trajectory metrics at
% the end of the path, so a long idle afterwards cannot dilute or inflate them.
if isnan(t_done) && strcmp(ref.type, 'path') && ~gated
    t_done = ref.t_start + (size(ref.points,1)-1)*ref.seg_time;
end
out.t_done = t_done;
out.p = p; out.ref_def = ref;
if fell
    warning('sp_sim: ball fell off at t = %.2f s', t_fell);
end
end

% -------------------------------------------------------------------------
function [rp, rv, ra, G] = gated_reference(ref, G, t, ball)
% Like the Pi's TriangleRun: slide (or jump) to the next point over seg_time,
% then hold it until the ball is within arrive_m for dwell_s, then move on.
rv = [0 0]; ra = [0 0];
if t < ref.t_start
    rp = ref.points(1,:); return;
end
if G.done
    rp = ref.points(end,:); return;
end
target = ref.points(G.k,:); Te = ref.seg_time; el = t - G.start;
if el < Te
    tau = el/Te; d = target - G.src;
    switch ref.profile
        case 'jump'
            rp = target;
        case 'cubic'
            u = 3*tau^2 - 2*tau^3; du = 6*tau*(1-tau)/Te; ddu = 6*(1-2*tau)/Te^2;
            rp = G.src + u*d; rv = du*d; ra = ddu*d;
        case 'smooth'
            u = 10*tau^3 - 15*tau^4 + 6*tau^5;
            du = (30*tau^2 - 60*tau^3 + 30*tau^4)/Te; ddu = (60*tau - 180*tau^2 + 120*tau^3)/Te^2;
            rp = G.src + u*d; rv = du*d; ra = ddu*d;
        otherwise
            rp = G.src + tau*d; rv = d/Te;
    end
    return;
end
rp = target;
if norm(ball - target) > G.arrive_m
    G.arrived = [];
elseif isempty(G.arrived)
    G.arrived = t;
elseif t - G.arrived >= G.dwell_s
    G.src = target; G.k = G.k + 1; G.start = t; G.arrived = [];
    if G.k > size(ref.points,1)
        G.done = true; rp = ref.points(end,:);
    else
        [rp, rv, ra, G] = gated_reference(ref, G, t, ball);
    end
end
end
