#pragma once
#include <stdint.h>

// ---------------- I2C / PCA9685 ----------------
constexpr uint8_t  PCA9685_ADDR = 0x40;      // Adafruit shield, no address jumpers bridged
constexpr uint32_t I2C_CLOCK_HZ = 400000;    // Wire.setClock; each channel write is a short transaction
constexpr float    PWM_FREQ_HZ  = 50.0f;     // standard analog-servo frame, 20 ms

// The PCA9685's oscillator is a free-running RC: nominal 25 MHz, real parts several percent off.
// This is the value the LIBRARY ASSUMES, not a measurement. Step 1 measures the real one; the pulse
// width scales as (assumed / real), so this single number sets the accuracy of every leg's calibration.
// Start from Adafruit's example value, then replace it with what the bring-up sketch solves.
constexpr uint32_t PCA9685_OSC_HZ = 27000000;   // TODO step 1: replace with the measured value

// ---------------- Leg -> channel map ----------------
// Legs are labelled with tape on the base. Their angular positions around the base are still
// unrecorded; the IK on the Pi needs them (see the open TODOs in CLAUDE.md).
constexpr uint8_t CH_A = 0;
constexpr uint8_t CH_B = 1;
constexpr uint8_t CH_C = 2;
constexpr uint8_t N_LEGS = 3;

// ---------------- Step 1 self-measurement ----------------
// Jumper from the channel-0 header's PWM (orange) pin to this Mega input. No ground wire needed:
// the shield already ties the Mega's ground to the PCA9685's. Keep clear of SDA/SCL (20/21).
constexpr uint8_t MEASURE_PIN = 7;

// ---------------- Per-leg calibration ----------------
// level_us, min_us, max_us, us_per_deg and sign are NOT here yet: they get measured per leg in
// steps 2-3 and the clones differ. Left absent on purpose, so nothing can silently use a guess.
