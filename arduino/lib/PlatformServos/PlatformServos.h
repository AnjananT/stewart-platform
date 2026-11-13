#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"

/*  The three legs, over the PCA9685.
 *
 *  Owns: the measured oscillator value, the 50 Hz frame, and the per-leg clamps.
 *  Does NOT own: angles, kinematics or control. The Pi sends microseconds; this clamps and writes.
 *
 *  The clamp is PER LEG and uses the limits as they were MEASURED (us), not converted from degrees.
 *  That matters: a wrong us_per_deg could otherwise widen the safety limits, and the whole point of
 *  the limits is that nothing upstream can move them. LEG_MAX_US came from jogging each leg until the
 *  linkage complained, so these are the mechanism's limits, not the servos'.
 *
 *  "Limp" means no pulse at all (full-off, not a 0 us pulse). An MG995 with no pulse has no holding
 *  torque and can be back-driven, which is what you want on a leg you are not testing. Note that the
 *  PCA9685 holds its last output forever, so stopping updates does NOT make anything safe: the
 *  watchdog has to actively write level, and limp() has to actively write full-off.
 */
class PlatformServos {
public:
  PlatformServos() : _pwm(PCA9685_ADDR) {}

  // Wire + chip + oscillator + 50 Hz, then every leg limp. False if the chip did not answer.
  bool begin();

  void setPulseUs(uint8_t leg, uint16_t us);   // clamped to that leg's own limits
  void setAll(const uint16_t us[N_LEGS]);      // all three, clamped, then written back to back
  void level();                                // all legs to their measured level_us
  void limp(uint8_t leg);
  void limpAll();
  void setMonitor(uint16_t us);                // spare channel, for the D22 probe

  uint16_t pulseUs(uint8_t leg)  const { return _us[leg]; }      // last value actually applied
  bool     isDriven(uint8_t leg) const { return _driven[leg]; }
  uint16_t clampUs(uint8_t leg, int32_t us) const;
  bool     wasClamped()          const { return _clamped; }      // did the last write hit a limit
  uint8_t  prescale()                  { return _pwm.readPrescale(); }
  float    tickUs();

private:
  void write(uint8_t leg);

  Adafruit_PWMServoDriver _pwm;
  uint16_t _us[N_LEGS];
  bool     _driven[N_LEGS];
  mutable bool _clamped = false;
};
