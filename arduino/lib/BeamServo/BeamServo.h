#pragma once
#include <Arduino.h>
#include <Servo.h>

constexpr int SERVO_PIN       = 9;
constexpr int SERVO_CENTER_US = 820;   // beam level: the ball rolls one way at 820 and the other way at 830
constexpr int SERVO_RANGE_US  = 300;   // control authority each way
constexpr int SERVO_MIN_US    = 500;   // hard safety limits
constexpr int SERVO_MAX_US    = 1150;

class BeamServo {
public:
  BeamServo(int pin, int centerUs, int rangeUs, int minUs, int maxUs);
  void begin();                 // attach + go to level
  void setCommand(float u);     // u in [-1, 1]: -1 = full one way, +1 = full other way
  void setPulseUs(int us);      // raw pulse, still hard-clamped (for calibration/debug)
  int  pulseUs() const { return _us; }

private:
  Servo _servo;
  int _pin, _center, _range, _min, _max, _us;
};