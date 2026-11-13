#include "PlatformServos.h"

bool PlatformServos::begin() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);

  _pwm.begin();
  _pwm.setOscillatorFrequency(PCA9685_OSC_HZ);   // measured; see config.h
  _pwm.setPWMFreq(PWM_FREQ_HZ);
  delay(5);                                      // setPWMFreq sleeps and wakes the chip

  for (uint8_t i = 0; i < N_LEGS; i++) {
    _us[i]     = LEG_LEVEL_US[i];
    _driven[i] = false;
  }
  limpAll();

  // Read PRE_SCALE back. A missing or unseated shield NACKs silently, so without this check every
  // later write would appear to succeed while nothing was driven at all.
  return _pwm.readPrescale() > 0;
}

uint16_t PlatformServos::clampUs(uint8_t leg, int32_t us) const {
  int32_t lo = PULSE_MIN_US;
  int32_t hi = (int32_t)LEG_MAX_US[leg] < (int32_t)PULSE_MAX_US ? LEG_MAX_US[leg] : PULSE_MAX_US;
  _clamped = (us < lo || us > hi);
  if (us < lo) us = lo;
  if (us > hi) us = hi;
  return (uint16_t)us;
}

void PlatformServos::write(uint8_t leg) {
  if (_driven[leg]) _pwm.writeMicroseconds(LEG_CH[leg], _us[leg]);
  else              _pwm.setPin(LEG_CH[leg], 0);   // full-off: no pulse at all, so the servo is limp
}

void PlatformServos::setPulseUs(uint8_t leg, uint16_t us) {
  _us[leg]     = clampUs(leg, us);
  _driven[leg] = true;
  write(leg);
}

void PlatformServos::setAll(const uint16_t us[N_LEGS]) {
  // Clamp all three first, then write all three, so the legs land as close together as three I2C
  // transactions allow. Tighter still would be one auto-increment burst across the channels; not
  // worth it at 50-60 Hz, but that is the lever if the legs ever need to step truly simultaneously.
  bool anyClamped = false;
  for (uint8_t i = 0; i < N_LEGS; i++) {
    _us[i] = clampUs(i, us[i]);
    anyClamped |= _clamped;
    _driven[i] = true;
  }
  for (uint8_t i = 0; i < N_LEGS; i++) write(i);
  _clamped = anyClamped;
}

void PlatformServos::level() {
  for (uint8_t i = 0; i < N_LEGS; i++) {
    _us[i]     = LEG_LEVEL_US[i];
    _driven[i] = true;
  }
  for (uint8_t i = 0; i < N_LEGS; i++) write(i);
  _clamped = false;
}

void PlatformServos::limp(uint8_t leg) {
  _driven[leg] = false;
  write(leg);
}

void PlatformServos::limpAll() {
  for (uint8_t i = 0; i < N_LEGS; i++) limp(i);
}

void PlatformServos::setMonitor(uint16_t us) {
  _pwm.writeMicroseconds(MONITOR_CH, us);
}

float PlatformServos::tickUs() {
  return 1e6f * (_pwm.readPrescale() + 1) / (float)PCA9685_OSC_HZ;
}
