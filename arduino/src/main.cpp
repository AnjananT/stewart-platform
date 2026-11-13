/*  Stewart platform: the Mega as a thin 3-channel actuator board.
 *
 *  The Pi owns vision, PID, inverse kinematics and the servo calibration model, and sends finished
 *  PULSE WIDTHS. This board only clamps them per leg, drives the PCA9685, and levels on timeout.
 *  Microseconds rather than degrees because the clamps were measured in us: converting them through
 *  us_per_deg would let a calibration error widen the safety limits.
 *
 *  LINE COMMANDS (from the Pi, uppercase, newline-terminated)
 *    L                  enter link mode and arm the watchdog
 *    O                  leave link mode, level all legs
 *    S,<a>,<b>,<c>      pulse widths in us for legs A, B, C. Clamped per leg. A malformed line is
 *                       ignored entirely, never half-applied.
 *    U                  reply U,<a>,<b>,<c> with the us actually applied after clamping
 *    I                  reply I,<levels...>,<limits...> so the Pi can check its model agrees
 *
 *  DEBUG KEYS (serial monitor, lowercase/symbols, only at the start of a line so they can never be
 *  mistaken for a command). Uppercase is reserved for the Pi.
 *    0 1 2  select the leg the jog keys move; the others keep doing whatever they were doing
 *    g      drive all three      i  isolate the selected leg      o  all limp (panic)
 *    c      all legs to level    r  mark jog reference            w  print a config.h line
 *    [ ]    jog one tick    - +  jog 10 us    , .  jog 50 us
 *    < >    re-arrive at the same pulse with the arm moving DOWN / UP, to see hysteresis
 *    ?      state      h  help      s  I2C scan      m  measure the pulse on D22
 *
 *  WATCHDOG: in link mode, no valid S for 200 ms levels every leg. It runs on its own schedule in
 *  loop(), NOT inside any streaming function. The beam's watchdog lived inside the 100 Hz position
 *  stream; this board has no such stream, so a watchdog written the same way would never fire.
 *  It must also actively WRITE level, because the PCA9685 holds its last output forever: a board
 *  that merely stops updating leaves the servos exactly where they were.
 */
#include <Arduino.h>
#include <stdlib.h>
#include "PlatformServos.h"
#include "config.h"

PlatformServos servos;

enum class Drive : uint8_t { NONE, ONE, ALL };

constexpr uint32_t CMD_TIMEOUT_MS = 200;
constexpr uint32_t REASSERT_MS    = 1000;   // re-write level while still timed out, in case of I2C loss

bool     linkMode = false;
bool     timedOut = false;
uint32_t lastCmdMs = 0, lastAssertMs = 0;

Drive    drive = Drive::NONE;
uint8_t  sel   = 0;
uint16_t legUs[N_LEGS];
uint16_t refUs = 0;

char    rxBuf[32];
uint8_t rxLen = 0;

// ---------------------------------------------------------------- outputs

void applyDrive() {
  for (uint8_t i = 0; i < N_LEGS; i++) {
    bool on = (drive == Drive::ALL) || (drive == Drive::ONE && i == sel);
    if (on) servos.setPulseUs(i, legUs[i]);
    else    servos.limp(i);
  }
  servos.setMonitor(servos.clampUs(sel, legUs[sel]));
}

void reportApplied() {
  Serial.print(F("U"));
  for (uint8_t i = 0; i < N_LEGS; i++) { Serial.print(','); Serial.print(servos.pulseUs(i)); }
  Serial.println();
}

// ---------------------------------------------------------------- line commands

// Three comma-separated integers and nothing else. Returns false on anything malformed, so the
// caller can drop the whole line rather than apply part of it.
bool parseThree(const char *s, long out[N_LEGS]) {
  for (uint8_t i = 0; i < N_LEGS; i++) {
    char *end;
    long v = strtol(s, &end, 10);
    if (end == s) return false;                 // no digits where a number was due
    out[i] = v;
    s = end;
    if (i < N_LEGS - 1) {
      if (*s != ',') return false;
      s++;
    }
  }
  while (*s == ' ') s++;
  return *s == '\0';                            // trailing junk is a malformed line
}

void handleLine(const char *line) {
  switch (line[0]) {
    case 'L':
      linkMode  = true;
      timedOut  = false;
      lastCmdMs = millis();
      drive     = Drive::ALL;
      Serial.println(F("L,ok"));
      break;

    case 'O':
      linkMode = false;
      timedOut = false;
      drive    = Drive::ALL;
      servos.level();
      for (uint8_t i = 0; i < N_LEGS; i++) legUs[i] = servos.pulseUs(i);
      Serial.println(F("O,ok"));
      break;

    case 'S': {
      if (line[1] != ',') return;
      long v[N_LEGS];
      if (!parseThree(line + 2, v)) return;     // ignored, not half-applied
      uint16_t us[N_LEGS];
      for (uint8_t i = 0; i < N_LEGS; i++) {
        us[i] = (uint16_t)constrain(v[i], 0L, 65535L);
        legUs[i] = us[i];
      }
      drive = Drive::ALL;
      servos.setAll(us);
      for (uint8_t i = 0; i < N_LEGS; i++) legUs[i] = servos.pulseUs(i);
      lastCmdMs = millis();
      timedOut  = false;
      break;
    }

    case 'U':
      reportApplied();
      break;

    case 'I':
      Serial.print(F("I"));
      for (uint8_t i = 0; i < N_LEGS; i++) { Serial.print(','); Serial.print(LEG_LEVEL_US[i]); }
      for (uint8_t i = 0; i < N_LEGS; i++) {
        Serial.print(','); Serial.print(PULSE_MIN_US);
        Serial.print(','); Serial.print(LEG_MAX_US[i]);
      }
      Serial.println();
      break;

    default: break;
  }
}

// ---------------------------------------------------------------- watchdog

void serviceWatchdog() {
  if (!linkMode) return;
  if (millis() - lastCmdMs <= CMD_TIMEOUT_MS) return;

  if (!timedOut) {
    timedOut     = true;
    lastAssertMs = millis();
    servos.level();
    for (uint8_t i = 0; i < N_LEGS; i++) legUs[i] = servos.pulseUs(i);
    Serial.println(F("W,timeout,levelled"));
  } else if (millis() - lastAssertMs >= REASSERT_MS) {
    lastAssertMs = millis();
    servos.level();                             // cheap insurance against a dropped I2C write
  }
}

// ---------------------------------------------------------------- calibration keys

void jog(int16_t deltaUs) {
  int32_t next = (int32_t)legUs[sel] + deltaUs;
  legUs[sel] = servos.clampUs(sel, next);
  applyDrive();
  Serial.print((char)('A' + sel));
  Serial.print(F("  ")); Serial.print(legUs[sel]); Serial.print(F(" us"));
  if (!servos.isDriven(sel)) Serial.print(F(" (limp: this is where it will engage)"));
  if (refUs) {
    int d = (int)legUs[sel] - (int)refUs;
    Serial.print(F("   ref ")); if (d > 0) Serial.print('+'); Serial.print(d);
  }
  Serial.println();
}

// Re-approach the same commanded pulse from one side. sign is -1 on every leg, so going away to a
// LOWER us parks the arm high and it descends into the target; away to a HIGHER us parks it low and
// it climbs in. Any difference in where it settles is hysteresis, and level cannot be defined finer.
void approach(int16_t fromDelta) {
  if (!servos.isDriven(sel)) { Serial.println(F("that leg is limp")); return; }
  uint16_t target = servos.clampUs(sel, legUs[sel]);
  uint16_t away   = servos.clampUs(sel, (int32_t)target + fromDelta);
  servos.setPulseUs(sel, away);
  delay(400);
  servos.setPulseUs(sel, target);
  delay(400);
  Serial.print((char)('A' + sel));
  Serial.print(F("  at ")); Serial.print(target);
  Serial.print(F(" us, arrived from ")); Serial.println(away);
}

void printState() {
  Serial.print(F("link ")); Serial.print(linkMode ? F("ON") : F("off"));
  if (linkMode && timedOut) Serial.print(F(" (TIMED OUT, levelled)"));
  Serial.print(F("   drive "));
  if      (drive == Drive::NONE) Serial.println(F("none, all limp"));
  else if (drive == Drive::ALL)  Serial.println(F("all three"));
  else                           Serial.println(F("isolated"));
  for (uint8_t i = 0; i < N_LEGS; i++) {
    Serial.print(i == sel ? F("> ") : F("  "));
    Serial.print((char)('A' + i));
    Serial.print(F(" ch")); Serial.print(LEG_CH[i]);
    Serial.print(F("  ")); Serial.print(servos.pulseUs(i));
    Serial.print(F(" us  limits ")); Serial.print(PULSE_MIN_US);
    Serial.print('-'); Serial.print(LEG_MAX_US[i]);
    Serial.print(F("  level ")); Serial.print(LEG_LEVEL_US[i]);
    Serial.print(F("  ")); Serial.print(servos.isDriven(i) ? F("driven") : F("limp"));
    if (i == sel && refUs) {
      int d = (int)legUs[i] - (int)refUs;
      Serial.print(F("   ref ")); Serial.print(refUs);
      Serial.print(F(", delta ")); Serial.print(d);
      Serial.print(F(" us (/30 deg = ")); Serial.print(d / 30.0, 2); Serial.print(F(" us/deg)"));
    }
    Serial.println();
  }
  Serial.print(F("tick ")); Serial.print(servos.tickUs(), 2);
  Serial.print(F(" us   prescale ")); Serial.println(servos.prescale());
}

void printConfigLine() {
  Serial.print(F("constexpr uint16_t LEG_LEVEL_US[N_LEGS] = {"));
  for (uint8_t i = 0; i < N_LEGS; i++) {
    Serial.print(legUs[i]);
    if (i < N_LEGS - 1) Serial.print(F(", "));
  }
  Serial.println(F("};   // A, B, C"));
}

void scanI2C() {
  Serial.println(F("I2C scan:"));
  bool shield = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    Serial.print(F("  0x")); Serial.print(addr, HEX);
    if (addr == PCA9685_ADDR) { shield = true; Serial.print(F("  <- the shield")); }
    Serial.println();
  }
  if (!shield) Serial.println(F("  0x40 did not answer. Check the shield is seated."));
}

// uint32_t sums on purpose: AVR int is 16-bit and 16 * 20000 us overflows it.
void measurePulse() {
  uint32_t hiSum = 0, loSum = 0;
  uint8_t  n = 0;
  for (uint8_t i = 0; i < 16; i++) {
    uint32_t hi = pulseIn(MEASURE_PIN, HIGH, 100000UL);
    uint32_t lo = pulseIn(MEASURE_PIN, LOW,  100000UL);
    if (hi == 0 || lo == 0) continue;
    hiSum += hi; loSum += lo; n++;
  }
  if (n == 0) {
    Serial.print(F("no pulses on D")); Serial.print(MEASURE_PIN);
    Serial.print(F(". Jumper it to the TOP pin (PWM) of channel ")); Serial.println(MONITOR_CH);
    return;
  }
  float pulseUs  = (float)hiSum / n;
  float periodUs = (float)(hiSum + loSum) / n;
  Serial.print(F("monitor ")); Serial.print(pulseUs, 1);
  Serial.print(F(" us   period ")); Serial.print(periodUs, 0);
  Serial.print(F(" us = ")); Serial.print(1e6 / periodUs, 2); Serial.println(F(" Hz"));
  Serial.print(F("oscillator from period "));
  Serial.println((uint32_t)(4096.0 * (servos.prescale() + 1) * 1e6 / periodUs + 0.5));
}

void help() {
  Serial.println(F("legs   0/1/2 select   g all   i isolate   o LIMP   c level all   r ref   w config"));
  Serial.println(F("jog    [ ] tick   - + 10us   , . 50us   < arm arrives DOWN   > arrives UP"));
  Serial.println(F("info   ? state   h help   s scan   m measure D22"));
  Serial.println(F("Pi     L link   O stop+level   S,a,b,c us   U applied   I calibration"));
}

bool handleKey(char c) {
  switch (c) {
    case '0': case '1': case '2':
      sel = c - '0'; refUs = 0; applyDrive();
      Serial.print(F("leg ")); Serial.print((char)('A' + sel)); Serial.println(F(" selected"));
      return true;
    case 'g': drive = Drive::ALL;  applyDrive(); Serial.println(F("all three driven")); return true;
    case 'i': drive = Drive::ONE;  applyDrive(); Serial.println(F("isolated, other two limp")); return true;
    case 'o': drive = Drive::NONE; applyDrive(); Serial.println(F("all legs limp")); return true;
    case 'c':
      drive = Drive::ALL;
      servos.level();
      for (uint8_t i = 0; i < N_LEGS; i++) legUs[i] = servos.pulseUs(i);
      Serial.println(F("all legs to level")); return true;
    case 'r': refUs = legUs[sel];
      Serial.print(F("reference ")); Serial.println(refUs); return true;
    case ']': jog(+(int16_t)(servos.tickUs() + 0.5f)); return true;
    case '[': jog(-(int16_t)(servos.tickUs() + 0.5f)); return true;
    case '+': case '=': jog(+JOG_MED_US);    return true;
    case '-': jog(-JOG_MED_US);              return true;
    case '.': jog(+JOG_COARSE_US);           return true;
    case ',': jog(-JOG_COARSE_US);           return true;
    case '<': approach(-APPROACH_US);        return true;
    case '>': approach(+APPROACH_US);        return true;
    case 'w': printConfigLine();  return true;
    case '?': printState();       return true;
    case 'h': help();             return true;
    case 's': scanI2C();          return true;
    case 'm': measurePulse();     return true;
    default:  return false;       // not a debug key: let it start a line command
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (rxLen == 0 && handleKey(c)) continue;        // debug keys only at the start of a line
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxLen) handleLine(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;                                     // overflow: drop the whole line
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(MEASURE_PIN, INPUT);

  bool ok = servos.begin();
  for (uint8_t i = 0; i < N_LEGS; i++) legUs[i] = LEG_LEVEL_US[i];

  Serial.println(F("\n== stewart platform actuator board =="));
  if (!ok) {
    Serial.println(F("PCA9685 did not answer. Legs stay limp. Press s to scan."));
    drive = Drive::NONE;
  } else if (LEVELS_MEASURED) {
    drive = Drive::ALL;
    Serial.println(F("all three legs driven at level. o = limp. Supply needs ~3 A."));
  } else {
    drive = Drive::NONE;
    Serial.println(F("level_us NOT measured: legs stay limp until g."));
  }
  applyDrive();
  help();
}

void loop() {
  handleSerial();
  serviceWatchdog();
}
