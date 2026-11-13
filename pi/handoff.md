# Camera / ball detection — handoff

Owner: CV. Consumer: the control loop (AJ, firmware/controls).

Ported from the beam balancer (`AnjananT/beam-balance`, `pi/camera_source.py`), where this detection
worked well for part 1. **None of it has been run against a real camera yet** — the 1D→2D changes are
untested, and calibration has never been done on the platform.

## The contract — the only part that must not change silently

```python
CameraSource().read() -> (valid, x_m, y_m, t_s)   or None if no frame arrived
```

- **metres**, origin at the plate centre, `+x` right in the image, `+y` up
- `valid=False` when the ball is not found (the controller levels the plate after 0.5 s of this)
- `t_s` **must** be `time.perf_counter()`. Not `time.monotonic()` — on Windows that only ticks every
  15.6 ms, which wrecks the PID's measured `dt`.

Internals are yours to rewrite. Change the signature or the units and tell controls first.

## Files

| | |
|---|---|
| `camera_source.py` | the source itself. Run it standalone for a live view: `python camera_source.py` |
| `camera_cal.py` | writes `camera.json`. Run this first. |
| `camera.json` | HSV thresholds, plate centre/rim in pixels, plate radius, exposure |

```
.venv\Scripts\python camera_cal.py      # calibrate
.venv\Scripts\python camera_source.py   # verify, q to quit
```

Calibration: exposure with `-`/`=`, **left**-click the ball several times (lit side and shaded side),
then **right**-click the plate centre, then **right**-click a point on the rim. `q` saves.

## Current state

- Plate is **300 mm diameter**, measured with a ruler, so `plate_radius_m: 0.15`.
- HSV is seeded from the beam's tuned values for the orange ping-pong ball, so it may need no change.
- At 640×480 that gives ~0.68 mm/px and a ball ~59 px across. Comfortable; no need for more
  resolution, which would only cost frame rate.
- `center_px` / `rim_px` in the JSON are placeholders. Calibration overwrites them.

## What to check when you first run it

1. Ball tracked across the **whole** plate, including the edges — not just the middle.
2. x/y reads about **±150 mm at the rim**. That cross-checks the pixel scale against the real plate.
3. **fps holds at 30.** This is the one that matters most — see below.

## Frame rate is loop delay, and it caps the controller

On the beam we measured end-to-end delay at **~0.18 s with the camera** versus ~0.07 s with the
phototransistor array, and that delay is what forced the camera gains down from `kp 8.0` to `kp 3.5`.
Stiffer than that and it rang instead of settling.

So frame time is not a nicety here, it is the binding constraint on how well the thing balances.
Two specifics:

- Exposure is fixed deliberately. Auto-exposure stretches frames in a dim scene — a C270 drops to
  16.5 fps once exposure passes ~33 ms. If you see ~16 fps, that is what happened.
- More light lets you shorten exposure, which is the cheapest real improvement available.

If you can get above 30 fps, or cut latency another way, that directly buys control performance.

## Two things you do NOT need to worry about

**Axis directions.** Don't spend a meeting agreeing them. Whichever way `+x` and `+y` point, the
controller measures the leg→ball-direction mapping end to end afterwards, and that absorbs the
camera's rotation, the leg positions and every sign convention at once. Just keep it consistent.

**Absolute accuracy, for now.** A scale error is a gain change, and the gains are tuned empirically,
so the ball balances either way. It matters later for the report (Q11 reports trajectory error in mm
and inherits this scale directly), so the 150 mm is worth re-checking before any logged runs.

## Known limitation

The pixel→metre scale is a single uniform number, which assumes the camera looks **roughly straight
down**. A camera at a noticeable angle images the plate as an ellipse and this mapping goes wrong
towards the edges. The live view draws the calibrated rim circle — if it doesn't sit on the real rim
all the way round, that assumption has broken and we need a homography (4 clicked points) instead.

## How detection works

HSV threshold → blobs → keep the round one of about the right size. The size and roundness gate is
the part worth keeping: it is what stops a hand, a glare spot or an orange sleeve being read as the
ball. The region of interest is the plate disc, so anything off the plate is masked out entirely.

Tuning knobs are all in `camera_cal.py`'s output: widen HSV if the ball drops out in shadow, tighten
it if something else gets picked up. The mask window during calibration should show the ball as a
solid white blob and nothing else white.
