# Stewart platform simulation

Closed-loop model of the 3-DOF Stewart platform my group built for MTE 380 (UWaterloo, Fall 2026).
A ping pong ball sits on a plate tilted by three servo-driven legs, and a 30 fps camera over
AprilTags reports where it is. I wrote this to answer the two analysis questions we were graded
on and to choose gains without burning bench time.

Plain MATLAB. No Simulink, no toolboxes.

## The model

The useful property of this sim is that it runs a copy of the Pi's actual controller against the
real platform geometry, so a gain that looks good here is a gain worth trying on the bench.

![Platform drawn from the IK, level and tilted](kinematics_pose.png)

**Ball** — thin shell, so `x'' = (3/5)·g·sin(tilt)`, projected into the camera's flat x-y frame.
A double integrator with no natural damping, which is why the derivative term carries the system.

**Camera** — 30 fps (timed over 240 frames), 1 mm position noise, and 150 ms of sensing delay.
Only 42.5 ms of that delay was measured on the vision pipeline. The rest is fitted: it is the
value that makes the sim reproduce our logged hardware triangle runs, and I believe it is V4L2
capture buffering. With servo dynamics on top, the loop total is about 180 ms.

**Controller** — `pid.py` as written, not an idealisation of it. Derivative on measurement
filtered at 4 Hz, proportional push capped beyond 35 mm, integral active only within 35 mm and
clamped at 0.15 m/s², both axes scaled together when a leg saturates. Gains are set in Pi units
(m/s² of ball acceleration) and converted to tilt with the mixer's 3/5·g.

**Actuators** — tilt command goes through inverse kinematics to three servo angles, gets
quantised to 0.44° by the 12-bit PCA9685, clamped to travel, lagged 30 ms and rate limited to
300°/s, then forward kinematics recovers the tilt the ball actually feels. That IK/FK round trip
is the point: it lets servo limits show up in the ball's motion instead of being assumed away.

Tilt authority is small — about 0.18 m/s², roughly 1.75° — which bounds how fast any move can be.

## Q2 — overshoot approaching the centre

Ball released 85 mm from the centre, commanded to the centre.

![Overshoot vs Kd](q2_overshoot_vs_kd.png)

| Kd (Pi) | 2nd-order prediction | Ideal sim | Real sim | Settling |
|---|---|---|---|---|
| 1.5 | 28.1% | 21.2% | 35.3% | never |
| 2.0 | 16.3% | 12.5% | 18.9% | 3.85 s |
| 2.5 | 8.1% | 7.3% | 6.9% | 2.54 s |
| 3.0 | 2.8% | 5.1% | **4.3%** | **2.11 s** |
| 4.0 | 0.0% | 5.4% | 7.4% | 5.74 s |
| 5.0 | 0.0% | 6.3% | 8.1% | never |
| 6.0 | 0.0% | 7.2% | 8.0% | never |

The closed-form prediction says overshoot should vanish above Kd ≈ 4. It doesn't. The realistic
model bottoms out near 4% and then climbs again, and settling time falls apart entirely past
Kd 4. That divergence is the 180 ms loop delay and the derivative noise it amplifies — adding
damping stops helping once your velocity estimate is mostly stale and noisy. Analysis alone
would have sent us the wrong way.

Searching Kp against Kd for the lowest overshoot that still settles inside 3 s lands on
**Kp 5.0, Kd 3.0 → 4.1% overshoot, 1.69 s**. The hardware was running Kd 2.5; moving it to 3.0
is worth about 2.6 points of overshoot and half a second of settling.

![Kp x Kd search](q2_gain_search.png)

## Q11 — measuring and reducing trajectory error

The hardware path: A → B → C → centre, 2 s per segment, corners taken from the run log. Each
corner is held until the ball is within 15 mm for 0.3 s before the next segment starts, matching
the Pi's arrival gating. Both error measures are scored over the path only, ending when the ball
is accepted at the last waypoint — otherwise the numbers just measure how long the ball idled in
the deadband afterwards.

![Triangle paths](q11_paths.png)

| Setpoint scheme | Tracking RMS | Contour RMS / max | Path done |
|---|---|---|---|
| Jump corner to corner | 59.0 mm | **1.6 / 3.7 mm** | 8.88 s |
| Slide, constant speed | 31.4 mm | 5.0 / 9.5 mm | 10.45 s |
| Smooth slide + feedforward | **8.3 mm** | 3.8 / 10.0 mm | **7.98 s** |

The jump scheme has the best contour error and the worst tracking error, by a factor of seven.
Both numbers are right, and they are the reason to report both. Jumping the setpoint straight to
the next corner means the ball crawls more or less along the line — so it is never far from the
path — but it is nowhere near where it is supposed to be at that instant. Tracking error catches
that; contour error cannot. The smooth slide with feedforward is the only scheme that is good on
the measure that reflects following a trajectory rather than merely ending up on one.

![Error over time](q11_error_vs_time.png)

Re-searching gains for the smooth scheme gives **Kp 3.0, Kd 4.0 → 2.7 mm contour RMS**, against
3.8 mm at the gains we ran.

## Running it

Three entry points, each standalone, each regenerating its own figures and CSV:

| Script | Produces |
|---|---|
| `q2_overshoot` | `q2_overshoot_vs_kd.png`, `q2_step_response.png`, `q2_gain_search.png`, two CSVs |
| `q11_trajectory` | `q11_paths.png`, `q11_error_vs_time.png`, `q11_gain_search.png`, two CSVs |
| `kinematics_figure` | `kinematics_pose.png` |

Everything else is the model. Every parameter lives in `sp_params.m`; `sp_sim.m` is the loop,
`sp_ik.m` and `sp_fk.m` are the kinematics, and `sp_set_gains.m` converts Pi-unit gains to sim
units.

## What it doesn't model

No friction or stiction, no ball spin or slip, no plate flex. The sim commands the legs through
exact inverse kinematics where the Pi uses a linear mixer, which is within about 1% at the tilts
that matter and up to 8% at full tilt. Camera noise is Gaussian by assumption rather than
measurement, and it is the least certain input I have: on the Q2 step it accounts for roughly
half the residual overshoot, so it is the first thing I would measure properly before trusting
the last point or two of any of these numbers.
