# MTE 380 Stewart Platform: Firmware Agent Handoff

## Your role
Teach me (AJ) how to build the Stewart platform firmware; don't just dump code.
- Go **one step at a time**. Each step should end with something I can flash and test. Wait for my results before moving on.
- Explain the **why** (electrical, timing, CS reasoning) before the code. I ask "why X?" a lot, so answer it properly.
- When I ask for code, give complete files I can drop in, not fragments.
- **Read the existing beam-balancer repo first.** This file describes it as of early October. It may have changed since then and the repo is the source of truth. Point out anything that differs.
- I'm the firmware/controls lead. Teammates handle mechanical and CV (camera/ball detection).

## Deadlines (the reason scope matters)
- **Pre-Game Day: Wed Nov 18, 2026.** I must show:
  - the vision system integrated with the platform controller
  - the ball balanced
  - the ball moved along a prescribed trajectory
  - answers to our chosen questions
- **Game Day + presentation: Wed Nov 25.** This is a second attempt; the higher score counts.
- **Final report: Dec 9** (10 pages). Equipment is also due back Dec 9.
- Our proposal questions:
  - **Q2:** eliminate overshoot when moving the ball to center (analysis, simulation, plots, implementation).
  - **Q11:** measure and reduce trajectory error.
  - Both need **logged commanded vs. measured ball position over time**, so build logging in from the start.
- **Priority:** get a working demo by Nov 18 first. Portfolio polish (CRC framing, unit tests, CI) comes after.

## What carries over from the beam balancer (part 1, worked perfectly)
Architecture (unchanged):
```
Camera → Raspberry Pi 5 (vision, PID, IK; all control in Python) ⇄ USB serial ⇄ Arduino Mega (thin I/O board)
```
- **The Mega has no control logic.** It receives actuator commands, enforces safety (clamps, watchdog) and drives the servos.
- PlatformIO project. Libraries go in their own subfolder under `lib/` (e.g. `lib/BeamServo/`), otherwise the header isn't found.
- `BeamServo` class: `setCommand(float -1..1)`, `setPulseUs()`, `pulseUs()`. Constants live in `config.h`.
- `main.cpp` serial handling: ASCII, 115200 baud, 32-byte rx line buffer, `StreamMode` enum (Off/Raw/Pos/Link).
  - Single-char debug keys only at the start of a line: `+`/`-` jog ±10 µs, `c` center, `h`/`l` full tilt.
  - Line commands: `L` = link mode, `O` = stop and level, `S,<cmd>` = servo command.
  - Arduino → Pi: `P,<x_mm>,<valid>` at a fixed 100 Hz, scheduled with `lastLinkUs += LINK_PERIOD_US`.
  - **Watchdog:** in link mode, no `S` for 200 ms → level the actuator.
- Python side (`pi/`):
  - Python 3.11, managed with `uv`: commit `pyproject.toml`, `uv.lock`, `.python-version`; gitignore `.venv/`.
  - `BeamLink(port)`: opens the port, sleeps 2 s (the Mega resets on port open), sends `L`. An RX thread parses lines.
  - Sensor-agnostic `PID` class: measured `dt`, derivative on measurement (filtered), anti-windup, clamped output.
- Gotchas we already hit:
  - **AVR `int` is 16-bit**, so `uint16_t − uint16_t` wraps. Cast before subtracting.
  - Calibration arrays in headers must be `const`/`constexpr`, or you get multiple-definition link errors.
  - The Servo library defaults to 1500 µs on `attach()`, so write the pulse first to avoid a startup jerk. Not relevant with the PCA9685; see below.
  - Close the PlatformIO serial monitor before running Python (only one program can hold the port).
  - Ports: Windows `COMx`, Pi `/dev/ttyACM0` (user must be in the `dialout` group).

## What's different for the Stewart platform
- **Three servos instead of one, driven through a PCA9685 shield** instead of the Servo library on D9.
- **No phototransistor array.** Ball position comes **only from the camera**, on the Pi. Drop `PtArray`, the mux pins and the `P,` stream.
- So the Mega becomes a pure **3-channel actuator board**: parse commands → per-leg calibration → clamp → PCA9685. Plus the watchdog and debug/calibration tools.

## Hardware
- **MCU:** Elegoo Arduino Mega 2560 R3. Powered and talked to over USB from the Pi (or a laptop during dev).
- **Servo driver:** Adafruit 16-Channel 12-bit PWM/Servo Shield (product 1411, PCA9685), **stacked on the Mega**.
  - I2C address **0x40** (no address jumpers). Uses the R3 SDA/SCL header pins (pins 20/21 on the Mega).
  - Check the Arduino stacking headers are actually soldered (Adafruit ships them loose).
- **Servos:** 3× **MG995** (same as the beam).
  - Analog servo, ~5 µs deadband, 4.8–7.2 V, current spikes ~1.5–2.5 A each.
  - Clone units vary, so **every leg needs its own calibration**.
- **Channel map:** leg **A = ch 0**, **B = ch 1**, **C = ch 2**. Legs are physically labelled with tape.
  - TODO: record which leg sits at which angle around the base (needed for the IK on the Pi).
- **Servo power:** 6.0 V bench supply into the shield's **blue V+ terminal block only**.
  - Needs 5 A+ capability. Start with a ~3 A current limit during bring-up.
  - The small wall adapter used for the beam is probably 1–2 A, which is **not enough** for three servos.
  - 470–1000 µF capacitor in the shield's capacitor slot.
  - Never connect V+ to the Mega's 5V/Vin. The shield already ties grounds together.
- **Servo plugs:** brown → GND, red → V+, orange → PWM. Match the labels printed on the shield.
- **Mechanism:** three servos at 120° around the base. Each drives a horn → pushrod → ball joint up to a round acrylic plate.
  - Arm geometry (horn length, rod length, base/plate radii) is needed for the IK. Get it from the course SolidWorks files on LEARN or measure.

## PCA9685 facts the firmware must respect
- 12-bit counter over the PWM period. At 50 Hz that's 20 ms / 4096 ≈ **4.9 µs per tick**.
  - This is coarser than the Servo library's 0.5 µs, but about equal to the MG995 deadband, so it's fine.
- The internal oscillator is inaccurate (nominal 25 MHz, real chips vary by several %).
  - Use `setOscillatorFrequency()` (Adafruit's example uses 27 MHz as a starting point).
  - **Verify with a scope/logic analyzer** that `writeMicroseconds(ch, 1500)` really produces 1500 µs. Otherwise calibrated values won't transfer between boards.
- After power-up the chip outputs nothing until configured. In `setup()`: `begin()`, then set the oscillator, then `setPWMFreq(50)`, then **immediately write each leg's level pulse**.
- **The chip holds its last output forever.** If the Mega hangs or the Pi stops talking, the servos stay where they were.
  - The watchdog must **actively write the level pulses** on timeout. "Stopped updating" ≠ "safe".
- I2C: use `Wire.setClock(400000)`.
  - Each channel write is a short I2C transaction.
  - Optional: write all 3 channels in one auto-increment burst so the legs update together.
- Library: `adafruit/Adafruit PWM Servo Driver Library` (`Adafruit_PWMServoDriver`).

## Proposed firmware design (confirm with me before building)
- **Interface decision:** the Pi sends **arm angles in degrees relative to level**, one per leg (that's what the IK produces naturally). The firmware owns the angle → µs mapping and the clamps, since it's the safety layer.
  - Alternative: the Pi sends raw µs. Explain the trade-off and let me choose.
- **`lib/PlatformServos/`**: wraps `Adafruit_PWMServoDriver`. Per-leg calibration struct in `config.h`:
  - `channel`
  - `level_us` (arm horizontal)
  - `us_per_deg` (measured; MG995 is nominally ~10 µs/deg)
  - `sign` (+1/−1, so +angle means arm up on every leg)
  - `min_us`, `max_us` (hard clamps)
  - Methods: `begin()`, `setAngleDeg(leg, deg)`, `setPulseUs(leg, us)`, `level()`, `pulseUs(leg)`.
- **Protocol** (ASCII 115200, extended from the beam):

  | Command | Meaning |
  |---|---|
  | `L` | Enter link mode |
  | `O` | Stop and level all legs |
  | `S,<a>,<b>,<c>` | Arm angles in degrees for legs A, B, C. Clamp each leg separately. A malformed line is ignored, not half-applied. |

  - Optional: Mega → Pi `U,<a_us>,<b_us>,<c_us>` echo at a low rate or on request, for logging/debug.
  - The camera runs at ~30–60 Hz. `S` lines are ~25 bytes (~2 ms at 115200), so bandwidth is fine.
- **Watchdog:** in link mode, no valid `S` for 200 ms → write level pulses to all legs.
- **Calibration/debug mode** (serial monitor, start of line only):
  - `0`/`1`/`2` select leg
  - `+`/`-` ±10 µs, `[`/`]` ±1 µs (≈ ±1 tick)
  - `c` level all
  - `?` print every leg's current µs
  - This is how `level_us`, `min_us`/`max_us` and `us_per_deg` get found.
- Optional, if time allows: a per-leg slew limit (max µs change per update) to soften current spikes.

## Bring-up plan (each step = a checkpoint I test)
1. **Shield, USB only, no servo power.** Run an I2C scanner and expect 0x40. Then check the scope on ch 0 for a 50 Hz / 1500 µs pulse and tune the oscillator value.
2. **Servo power on** (6 V, ~3 A limit), **leg A only.** Use the jog mode to find `level_us` and the safe min/max.
   - If the arm could bind, pop the ball link off first, find level, then reconnect.
   - Measure `us_per_deg`: jog to two known arm angles (e.g. level and +30° with a protractor/phone level).
3. Repeat step 2 for legs B and C. **Expect a different value for each leg.**
4. All three legs: command level, then small tilts. Watch the supply current, then raise the limit.
5. Link mode from Python: a 3-leg version of `BeamLink`. Send `S,0,0,0` and confirm the plate is level. Kill the script and confirm the plate levels within 200 ms.
6. Hand off to the Pi side: camera (x, y) → two PIDs (x→pitch, y→roll) → IK → `S,a,b,c`. Add logging for Q2/Q11.

## Repo layout
Same repo as the beam balancer, with the beam firmware kept intact:
```
firmware/beam/      # part 1, frozen
firmware/stewart/   # new PlatformIO project (platformio.ini, src/, lib/PlatformServos/, include/config.h)
pi/                 # shared Python; add StewartLink, 2D PositionSource, IK, trajectory, logging
```
- 2D PositionSource contract: `read() -> (valid, x_m, y_m, t_s)`, meters, 0 = plate center.
  - TODO: agree axis directions with the CV teammate.

## Open TODOs
- [ ] Confirm the beam repo's actual final state matches this file.
- [ ] Per-leg `level_us`, `min_us`, `max_us`, `us_per_deg`, `sign`.
- [ ] Oscillator frequency value after scope check.
- [ ] Leg A/B/C angular positions and platform geometry, for the IK.
- [ ] Bench supply rating confirmed.
- [ ] Angles vs. µs interface decision.

## After Nov 18 (portfolio work)
- Binary framed protocol with CRC-16, plus a sequence number.
  - Reference: Sahil Kale's `stewart-platform` repo uses a 10-byte packet at 921600 baud with a simple checksum. Do it better.
- Off-target, unit-tested packet parser; CI build.
- Kalman filter on camera position for a cleaner D term; latency measurement camera → servo.
