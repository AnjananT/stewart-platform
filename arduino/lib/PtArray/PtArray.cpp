#include "PtArray.h"

PtArray::PtArray(uint8_t selA, uint8_t selB, uint8_t selC, uint8_t outPin)
    : sel_{selA, selB, selC}, outPin_(outPin) {}

void PtArray::begin() {
    pinMode(sel_[0], OUTPUT);
    pinMode(sel_[1], OUTPUT);
    pinMode(sel_[2], OUTPUT);
}

uint16_t PtArray::readChannel(uint8_t channel) {
    for (uint8_t b = 0; b < 3; b++) {
        digitalWrite(sel_[b], (channel >> b) & 1);

    }
    delayMicroseconds(20);       // mux + node settle
    analogRead(outPin_);         // flush ADC sample cap
    return analogRead(outPin_);
}

void PtArray::readAll(uint16_t (&out)[N]) {
  for (uint8_t i = 0; i < N; i++) out[i] = readChannel(i);
}

float PtArray::readPositionMm(bool &valid) {
  uint16_t v[PtArray::N];
  readAll(v);

  float num = 0, den = 0;
  for (uint8_t i = 0; i < PtArray::N; i++) {
    float d = ((float)v[i] - OPEN_CAL[i]) / (COV_CAL[i] - OPEN_CAL[i]);
    d = constrain(d, 0.0f, 1.0f);
    if (d < 0.01f) d = 0;   // kill noise floor
    num += d * POS_MM[i];
    den += d;
  }
  valid = den > 0.3f && den < 4.0f;   // ball shadow covers 2-3 sensors; whole array dark = lamp off
  return valid ? num / den : 0.0f;
}