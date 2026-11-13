#include "BeamServo.h"

BeamServo::BeamServo(int pin, int centerUs, int rangeUs, int minUs, int maxUs)
  : _pin(pin), _center(centerUs), _range(rangeUs), _min(minUs), _max(maxUs), _us(centerUs) {}

void BeamServo::begin() {
  _us = constrain(_center, _min, _max);
  _servo.writeMicroseconds(_us);  // set pulse width first
  _servo.attach(_pin);            // then start outputting -> no jump
}

void BeamServo::setCommand(float u) {
  u = constrain(u, -1.0f, 1.0f);
  setPulseUs(_center + (int)(u * _range));
}

void BeamServo::setPulseUs(int us) {
  _us = constrain(us, _min, _max);   // nothing outside the safe range ever reaches the servo
  _servo.writeMicroseconds(_us);
}