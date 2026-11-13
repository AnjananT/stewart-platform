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

// ---------------- Per-leg calibration ----------------
// level_us, min_us, max_us, us_per_deg and sign are NOT here yet: they get measured per leg in
// steps 2-3 and the clones differ. Left absent on purpose, so nothing can silently use a guess.
