#pragma once
#include <stdint.h>

// ---------------- I2C / PCA9685 ----------------
constexpr uint8_t  PCA9685_ADDR = 0x40;      // Adafruit shield, no address jumpers bridged
constexpr uint32_t I2C_CLOCK_HZ = 400000;    // Wire.setClock; each channel write is a short transaction
constexpr float    PWM_FREQ_HZ  = 50.0f;     // standard analog-servo frame, 20 ms

// The PCA9685's oscillator is a free-running RC: nominal 25 MHz, real parts several percent off.
// This is the value the LIBRARY ASSUMES, not a measurement. Step 1 measures the real one; the pulse
// width scales as (assumed / real), so this single number sets the accuracy of every leg's calibration.
// MEASURED 2026-11-13 by the step-1 bring-up sketch, from the PWM period (immune to the per-write tick
// truncation that biases the pulse-width estimate high). Assuming Adafruit's 27 MHz example value gave
// a 21155 us period and 1580.8 us for a requested 1500 us: +5.38%, a pure gain error.
// This chip runs 2.2% above the nominal 25 MHz, which is ordinary for a free-running RC oscillator.
// It belongs to THIS PCA9685: a replacement shield must be re-measured, or every leg calibration shifts.
constexpr uint32_t PCA9685_OSC_HZ = 25557948;

// ---------------- Leg -> channel map ----------------
// Legs are labelled with tape on the base. Their angular positions around the base are still
// unrecorded; the IK on the Pi needs them (see the open TODOs in CLAUDE.md).
constexpr uint8_t CH_A = 0;
constexpr uint8_t CH_B = 1;
constexpr uint8_t CH_C = 2;
constexpr uint8_t N_LEGS = 3;

// ---------------- Step 1 self-measurement ----------------
// Jumper from a PWM pin to this Mega input. No ground wire needed: the shield already ties the Mega's
// ground to the PCA9685's.
//
// D22, not a low digital pin: the shield's header sits on the whole Uno footprint (D0-D13), so those
// pins are buried even though the shield only uses SDA/SCL, 5V and GND and leaves the rest
// unconnected. The shield is Uno-sized and the Mega is longer, so the D22-D53 double-row block at the
// far end is uncovered and reachable whether the stacking headers were soldered or the plain ones.
// With stacking headers any free Uno-footprint pin works too; pulseIn has no per-pin requirements.
constexpr uint8_t MEASURE_PIN = 22;

// Legs 0-2 have servos plugged into them, so there is no free pin there to probe. This spare channel
// gets the same pulse as the legs, purely so a jumper can reach it. Measuring it is just as good:
// the oscillator and PRE_SCALE are chip-wide registers, so every channel shares one time base and one
// period, and only the ON/OFF tick pair is per-channel. Change it if channel 3 is occupied.
constexpr uint8_t MONITOR_CH = 3;

// The duty-cycle test drives a channel far outside the servo pulse range, so it runs on a channel that
// must have NOTHING plugged into it. Never a leg channel: 50% duty at 50 Hz is a 10 ms pulse, roughly
// 4x an MG995's maximum, which parks the servo against an endstop and stalls it at 1.5-2.5 A.
constexpr uint8_t DUTY_TEST_CH = 15;

// Global sanity rails, the outer limit of what any analog servo will accept. These are NOT calibration:
// the tighter per-leg min_us/max_us come from steps 2-3. Nothing may reach the chip outside this band.
constexpr uint16_t PULSE_MIN_US = 500;
constexpr uint16_t PULSE_MAX_US = 2500;

constexpr uint8_t LEG_CH[N_LEGS] = {CH_A, CH_B, CH_C};

// ---------------- Per-leg calibration ----------------
// False makes the board boot with every leg limp instead of driven, which is what you want while
// these are still guesses: the serial monitor opening the port resets the Mega, and snapping three
// arms to a guess on every reset is how linkages bind.
constexpr bool LEVELS_MEASURED = true;

// Measured 2026-11-13, then trimmed for PLATE level with all three legs driven (step 4).
//   each arm horizontal on its own:   A 675,  B 680,  C 755
//   trimmed so the plate reads level: A 715,  B 680,  C 775
// Legs A and C needed 40 and 20 us MORE, i.e. both corners lowered. That gap is the point of step 4:
// each arm being horizontal is not the same as the plate being level, because rod lengths, ball-joint
// seating and where the plate mounts all differ. The trimmed set is the real calibration; the
// per-arm numbers are kept only to show how far apart the two definitions were.
constexpr uint16_t LEG_LEVEL_US[N_LEGS] = {715, 680, 775};   // A, B, C
// Hysteresis, measured with < and >: about ONE TICK (4.89 us) on every leg. The arm consistently
// falls short when climbing and lands true when descending, on all three, which is gravity - the
// servo quits inside its deadband while lifting the plate and is carried the rest of the way coming
// down. Systematic, so compensable, but a one-tick band is already the floor set by the PCA9685
// quantisation and the MG995's own ~5 us deadband. These values are the descending-arrival ones;
// the midpoint is under half a tick away, which the chip cannot address. So gap_us ~ 5 us and the
// beam's ServoGap is not worth porting unless something later proves otherwise.

// Decreasing us raises the arm on all three legs, so +angle (arm up) means -us everywhere. All three
// agree, which means the horns went onto the splines consistently; do not assume that survives a
// horn being taken off and refitted.
constexpr int8_t LEG_SIGN[N_LEGS] = {-1, -1, -1};            // A, B, C

// Travel limits, links attached, so these are the MECHANISM's limits and not the servos'. Re-measure
// if rod lengths, horn positions or the linkage change.
// Room about the TRIMMED level, which is what actually constrains the controller:
//   leg A  level 715, up 215 us, down 175 us   <- the binding constraint, after the step-4 trim
//   leg B  level 680, up 180 us, down 290 us
//   leg C  level 775, up 275 us, down 245 us
// The DOWN ends are real and differ per leg, as clones do. The UP ends are NOT measured: all three
// stopped at exactly 500, which is PULSE_MIN_US below, i.e. the firmware clamp. The linkage may well
// go higher. Symmetric tilt authority is the worst leg's worst direction: +/-175 us, about +/-17 deg
// at a nominal 10 us/deg. Lowering PULSE_MIN_US would NOT help: the binding direction is now DOWN on
// leg A, limited by the mechanism at 890. Trimming leg A lower would buy room back if needed.
constexpr uint16_t LEG_MAX_US[N_LEGS] = {890, 970, 1020};    // A, B, C

// Jog steps. The fine step is ONE TICK, computed at runtime from the measured oscillator and the
// prescale: at 4.89 us a tick, a 1 us step would do nothing four presses out of five and then jump a
// whole tick on the fifth. One tick is also about the MG995's deadband, so it is the finest move the
// hardware can actually make.
constexpr uint16_t JOG_MED_US   = 10;
constexpr uint16_t JOG_COARSE_US = 50;

// How far away the < and > keys go before returning to the commanded pulse, to measure hysteresis.
// Must be well past the deadband and any lash so the approach direction is unambiguous.
constexpr uint16_t APPROACH_US = 100;
