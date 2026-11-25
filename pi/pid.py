"""Sensor-agnostic PID.

Uses the measured dt between samples and low-pass filters the measured velocity. A smooth moving
reference can supply its own velocity for derivative feedback. The integral is clamped, doesn't
integrate while the output is saturated, and is cleared on discrete setpoint changes. Within the deadband I stops growing; P and D always
see the full error. With reset_i_at_target, I is also cleared whenever the ball reaches the target (the error
crosses zero or enters the deadband). Without it, I just keeps its value in the deadband, like shawnytron's.
Units follow the PositionSource (meters); the output is the servo command, clamped to +/-out_limit.
Callers can limit the proportional push or pause integration without resetting the velocity estimate.
"""
import math


def clamp(v, lim):
    return max(-lim, min(lim, v))


class PID:
    def __init__(self, kp, ki, kd, deadband=0.0, d_cutoff_hz=10.0, i_limit=1.2, out_limit=1.0, max_dt=0.1,
                 reset_i_at_target=True):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.deadband = deadband                       # m around the setpoint where I stops growing
        self.d_cutoff_hz = d_cutoff_hz                 # derivative low-pass; lower = less jitter, more lag
        self.i_limit = i_limit                         # max |I term|, in output units
        self.reset_i_at_target = reset_i_at_target     # False: I keeps its value on target, so it can hold a tilt
        self.out_limit = out_limit
        self.max_dt = max_dt                           # a longer gap restarts the derivative
        self.sp_prev = None
        self.reset()

    def reset(self):
        self.i_term = 0.0
        self.err_prev = None      # last step's error, to spot the ball reaching the target
        self.vel = 0.0            # filtered ball velocity, m/s
        self.x_prev = None
        self.t_prev = None
        self.terms = (0.0, 0.0, 0.0)

    def update(self, setpoint, x, t, *, proportional_scale=1.0, integrate=True, setpoint_velocity=None):
        if setpoint_velocity is None and self.sp_prev is not None and abs(setpoint - self.sp_prev) > 0.001:
            self.i_term = 0.0     # I was built up for the old target and would push the ball past the new one
            self.err_prev = None
        self.sp_prev = setpoint
        err = setpoint - x
        in_band = abs(err) <= self.deadband
        # The ball reached the target (crossed it or entered the deadband): drop the push I built up getting it
        # there so it doesn't carry the ball past. I then only acts while the ball is off target, which relies on
        # the servo center being level, since I can no longer hold a constant offset.
        reached = in_band or (self.err_prev is not None and err * self.err_prev <= 0)
        if self.reset_i_at_target and reached:
            self.i_term = 0.0
        self.err_prev = err
        dt = None if self.t_prev is None else t - self.t_prev
        new_step = dt is not None and 0 < dt <= self.max_dt
        if new_step:
            raw_vel = (x - self.x_prev) / dt
            tau = 1.0 / (2 * math.pi * self.d_cutoff_hz)
            self.vel += dt / (dt + tau) * (raw_vel - self.vel)
            self.x_prev, self.t_prev = x, t
        elif dt is None or dt > self.max_dt:
            self.vel = 0.0        # first sample or a gap: restart the derivative
            self.x_prev, self.t_prev = x, t
        # else dt == 0 (repeated timestamp): keep the old velocity and x_prev

        p = self.kp * err * proportional_scale
        d = self.kd * ((0.0 if setpoint_velocity is None else setpoint_velocity) - self.vel)
        # No integrating in the deadband, nor while saturated (the command can't follow, so I would wind up).
        if integrate and new_step and not in_band and abs(p + self.i_term + d) < self.out_limit:
            self.i_term = clamp(self.i_term + self.ki * err * dt, self.i_limit)
        self.terms = (p, self.i_term, d)
        return clamp(p + self.i_term + d, self.out_limit)
