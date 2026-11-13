/*  Step 1: PCA9685 bring-up.  Shield stacked on the Mega, USB only, SERVO POWER OFF (V+ empty).
 *
 *  Proves three things in order:
 *    1. I2C wiring / stacking headers  -> the scan finds 0x40
 *    2. The chip is configured         -> channel 0 puts out a 50 Hz square wave
 *                                         (after power-up it emits nothing until MODE1+PRE_SCALE are written)
 *    3. The oscillator value is honest -> writeMicroseconds(1500) really measures 1500 us
 *
 *  Why (3) needs doing at all: the library converts us -> ticks using the oscillator frequency we
 *  TELL it, and the chip plays those ticks back at its REAL rate. Prescale cancels, leaving
 *      us_actual = us_requested * f_assumed / f_real
 *  a pure gain error. So the error must be PROPORTIONAL to the pulse width; check 1000/1500/2000 us.
 *  A fixed offset instead would mean the problem is somewhere else.
 *
 *  Measuring it needs a better timebase than the PCA9685 has itself. Either a scope / logic analyser
 *  on any driven PWM pin, or this sketch: a female-to-male jumper from the TOP pin (PWM) of channel
 *  MONITOR_CH to the Mega MEASURE_PIN, and pulseIn times it against the Mega's 16 MHz crystal (~0.5%, vs several
 *  percent for the PCA9685 RC oscillator). It is a probe wire, not a connection the servos need; the
 *  legs stay plugged into 0-2 throughout. MONITOR_CH carries the same pulse as the legs purely so the
 *  jumper has a free pin to land on, and it measures the same thing because the oscillator and
 *  PRE_SCALE are chip-wide. No ground wire: the shield already ties the grounds together. Safe with
 *  no V+, because the chip logic runs off the Mega 5 V rail and its outputs are push-pull
 *  (MODE2 OUTDRV=1), giving a clean 0-5 V swing into a high-impedance input.
 *
 *  Serial 115200, single keys:
 *    s      scan I2C again
 *    m      measure 16 frames: requested vs measured, plus the oscillator value that would fix it
 *    a      apply the correction from the last measurement
 *    d      sample the measure pin raw: percent high and edge count, to tell "no signal" from "pulseIn unhappy"
 *    t      toggle 50% duty on DUTY_TEST_CH (an EMPTY channel), to check the output stage with a
 *           multimeter. Never on a leg: 50% at 50 Hz is a 10 ms pulse, ~4x an MG995's maximum, which
 *           stalls the servo against an endstop at 1.5-2.5 A.
 *
 *  NOTE: with servo power on and the pushrods attached, booting this writes 1500 us to all three legs
 *  straight away, and 1500 us is NOT a calibrated level on an uncalibrated leg. Pop the ball links off
 *  before powering the rail, as the bring-up plan says, or a leg can drive into a bind.
 *    + -    assumed oscillator +/- 100 kHz (manual nudge)
 *    1 2 3  request 1000 / 1500 / 2000 us
 *    ?      print the current state
 *
 *  Done when m shows measured == requested within a few us at all three pulse widths. Put the value
 *  from ? into PCA9685_OSC_HZ in include/config.h, then go to step 2 (servo power, leg A only).
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"

Adafruit_PWMServoDriver pwm(PCA9685_ADDR);

uint32_t oscHz  = PCA9685_OSC_HZ;   // what the library ASSUMES the oscillator runs at
uint16_t reqUs  = 1500;             // pulse width we ask for
uint32_t solved = 0;                // oscillator value from the last measurement; 0 = nothing measured yet
bool     dutyOn = false;            // true while the 50% duty test is driving the channels

constexpr uint8_t  N_FRAMES  = 16;        // frames averaged per measurement
// The LOW phase is 18.5 ms of a 20 ms frame, and pulseIn may have to sit through a whole frame before
// its pulse even starts: ~38 ms worst case. 100 ms keeps a comfortable margin over that.
constexpr uint32_t PULSE_TMO = 100000UL;

void writeAll(uint16_t us) {
  us = constrain(us, PULSE_MIN_US, PULSE_MAX_US);   // nothing out of range ever reaches a leg channel
  // Note for later: writeMicroseconds does an I2C READ of PRE_SCALE on every call, then a write.
  // Fine at bring-up; the real control loop should compute ticks itself and burst all three channels.
  pwm.writeMicroseconds(CH_A, us);
  pwm.writeMicroseconds(CH_B, us);
  pwm.writeMicroseconds(CH_C, us);
  pwm.writeMicroseconds(MONITOR_CH, us);   // same pulse on a spare pin, so the measure pin has something to probe
}

void applyOsc(uint32_t hz) {
  oscHz = hz;
  pwm.setOscillatorFrequency(oscHz);
  pwm.setPWMFreq(PWM_FREQ_HZ);   // recomputes PRE_SCALE from oscHz; sleeps and wakes the chip
  delay(5);
  writeAll(reqUs);               // the stored ON/OFF ticks mean something different under a new prescale
}

void scanI2C() {
  Serial.println(F("I2C scan:"));
  uint8_t found = 0;
  bool shield = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;    // 0 = the slave ACKed
    found++;
    Serial.print(F("  0x"));
    Serial.print(addr, HEX);
    if (addr == PCA9685_ADDR) {
      shield = true;
      Serial.print(F("  <- the shield"));
    }
    Serial.println();
  }
  if (!found)
    Serial.println(F("  nothing found. Check the stacking headers are soldered and the shield is seated."));
  else if (!shield)
    Serial.println(F("  something answered, but not 0x40. Check the address jumpers."));
}

// 16 frames of HIGH and LOW time. uint32_t sums on purpose: AVR int is 16-bit and 16 * 20000 us overflows.
bool measure(float &pulseUs, float &periodUs) {
  uint32_t hiSum = 0, loSum = 0;
  uint8_t  n = 0;
  for (uint8_t i = 0; i < N_FRAMES; i++) {
    uint32_t hi = pulseIn(MEASURE_PIN, HIGH, PULSE_TMO);
    uint32_t lo = pulseIn(MEASURE_PIN, LOW,  PULSE_TMO);
    if (hi == 0 || lo == 0) continue;             // timed out: no signal on the pin
    hiSum += hi;
    loSum += lo;
    n++;
  }
  if (n == 0) return false;
  pulseUs  = (float)hiSum / n;
  periodUs = (float)(hiSum + loSum) / n;
  return true;
}

// Raw pin sampling: much more forgiving than pulseIn, which needs a clean whole pulse. Any edges at all
// mean a live signal, which separates "nothing on the pin" from "signal is there but pulseIn is unhappy".
void rawSample() {
  uint32_t hi = 0, total = 0, edges = 0;
  int last = digitalRead(MEASURE_PIN);
  uint32_t t0 = millis();
  while (millis() - t0 < 200) {          // ~10 frames at 50 Hz
    int now = digitalRead(MEASURE_PIN);
    if (now != last) { edges++; last = now; }
    if (now) hi++;
    total++;
  }
  Serial.print(F("D")); Serial.print(MEASURE_PIN); Serial.print(F(": "));
  Serial.print(100.0 * hi / total, 1);
  Serial.print(F("% high over 200 ms, ")); Serial.print(edges); Serial.println(F(" edges"));
  if (edges == 0) {
    Serial.print(F("  0 edges: nothing is reaching the pin. The jumper runs from the TOP pin (PWM, not "
                   "V+ or GND) of channel "));
    Serial.print(MONITOR_CH);
    Serial.print(F(" to Mega D")); Serial.print(MEASURE_PIN);
    Serial.println(F(". Check both ends."));
  } else {
    Serial.println(F("  live signal. 1500 us in a 20 ms frame should read about 7.5% high."));
  }
}

// 50% duty straight into the tick registers, on a channel with nothing plugged into it. Duty is
// independent of the oscillator value, so this tests the output stage on its own, and a multimeter on
// DC volts averages the square wave: 50% of the 5 V swing reads ~2.5 V.
//
// It runs on DUTY_TEST_CH, never on a leg: 50% at 50 Hz is a 10 ms pulse, about 4x an MG995's maximum,
// which drives the servo into an endstop and stalls it there. The legs keep their servo pulse throughout.
void dutyTest() {
  dutyOn = !dutyOn;
  if (dutyOn) {
    pwm.setPWM(DUTY_TEST_CH, 0, 2048);
    Serial.print(F("50% duty on channel ")); Serial.print(DUTY_TEST_CH);
    Serial.println(F(" only. NOTHING may be plugged into that channel."));
    Serial.println(F("Multimeter on DC volts, its PWM pin to ground:"));
    Serial.println(F("  ~2.5 V  -> the chip drives fine, so the problem is the jumper or the pin."));
    Serial.println(F("  0 V     -> the chip is not driving. Remove anything on the OE pin and rescan."));
    Serial.println(F("legs 0-2 are untouched. press t again to park this channel"));
  } else {
    pwm.setPWM(DUTY_TEST_CH, 0, 0);      // park it fully off
    Serial.print(F("channel ")); Serial.print(DUTY_TEST_CH); Serial.println(F(" off"));
  }
}

void report() {
  float pulseUs, periodUs;
  if (!measure(pulseUs, periodUs)) {
    Serial.println(F("no whole pulses. Press d to see whether anything is on the pin at all."));
    return;
  }
  uint8_t pre = pwm.readPrescale();

  // From the pulse width: us_actual = us_req * f_assumed / f_real, so f_real = f_assumed * req / measured.
  // Biased HIGH by up to one tick (~4.9 us): writeMicroseconds truncates the tick count, so the pulse
  // comes out short, and a short measurement sits in the denominator and inflates the estimate.
  uint32_t fromPulse  = (uint32_t)((double)oscHz * reqUs / pulseUs + 0.5);
  // From the period: f_pwm = f_real / (4096 * (prescale+1)). The 12-bit counter is exact, so this is
  // immune to that truncation. This is the one to trust.
  uint32_t fromPeriod = (uint32_t)(4096.0 * (pre + 1) * 1e6 / periodUs + 0.5);

  Serial.print(F("requested ")); Serial.print(reqUs);
  Serial.print(F(" us   measured ")); Serial.print(pulseUs, 1);
  Serial.print(F(" us   error ")); Serial.print(100.0 * (pulseUs - reqUs) / reqUs, 2); Serial.println(F("%"));

  Serial.print(F("period ")); Serial.print(periodUs, 0);
  Serial.print(F(" us = ")); Serial.print(1e6 / periodUs, 2);
  Serial.print(F(" Hz   prescale ")); Serial.print(pre);
  Serial.print(F("   ")); Serial.print(periodUs / 4096.0, 2); Serial.println(F(" us/tick"));

  Serial.print(F("oscillator: assuming ")); Serial.println(oscHz);
  Serial.print(F("  from period      ")); Serial.print(fromPeriod); Serial.println(F("   <- apply this one"));
  Serial.print(F("  from pulse width ")); Serial.print(fromPulse);
  Serial.println(F("   (cross-check; a few tenths of a percent HIGHER is the tick truncation)"));

  solved = fromPeriod;
  Serial.println(F("press a to apply"));
}

void printState() {
  uint8_t pre = pwm.readPrescale();
  Serial.print(F("assumed osc ")); Serial.print(oscHz);
  Serial.print(F(" Hz   prescale ")); Serial.print(pre);
  Serial.print(F("   nominal ")); Serial.print(1e6 * (pre + 1) / oscHz, 3);
  Serial.print(F(" us/tick   requesting ")); Serial.print(reqUs); Serial.println(F(" us on all 3 channels"));
}

void handleKey(char c) {
  switch (c) {
    case 's': scanI2C();   break;
    case 'm': report();    break;
    case 'd': rawSample(); break;
    case 't': dutyTest();  break;
    case 'a':
      if (!solved) { Serial.println(F("nothing measured yet: press m first")); break; }
      applyOsc(solved);
      Serial.print(F("applied ")); Serial.println(oscHz);
      printState();
      break;
    case '+': applyOsc(oscHz + 100000UL); printState(); break;
    case '-': applyOsc(oscHz - 100000UL); printState(); break;
    case '1': reqUs = 1000; writeAll(reqUs); printState(); break;
    case '2': reqUs = 1500; writeAll(reqUs); printState(); break;
    case '3': reqUs = 2000; writeAll(reqUs); printState(); break;
    case '?': printState(); break;
    default:  break;      // ignore newlines and anything else
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(MEASURE_PIN, INPUT);
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);

  Serial.println(F("\n== PCA9685 bring-up, step 1. SERVO POWER MUST BE OFF. =="));
  scanI2C();

  pwm.begin();              // a missing chip will not hang here, it just NACKs: trust the scan above
  applyOsc(PCA9685_OSC_HZ);
  printState();
  Serial.print(F("probe: jumper the TOP pin (PWM) of channel ")); Serial.print(MONITOR_CH);
  Serial.print(F(" to Mega D")); Serial.print(MEASURE_PIN);
  Serial.println(F(" (on the exposed block past the shield). Legs stay in 0-2."));
  Serial.println(F("keys: s scan   m measure   a apply   d pin check   t duty test"));
  Serial.println(F("      +/- osc   1/2/3 pulse us   ? state"));
}

void loop() {
  while (Serial.available()) handleKey(Serial.read());
}
