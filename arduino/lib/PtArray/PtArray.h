#pragma once
#include <Arduino.h>

constexpr uint8_t PT_SEL_A = 2;  // select line A -> D2 
constexpr uint8_t PT_SEL_B = 3;  // select line B -> D3
constexpr uint8_t PT_SEL_C = 4;  // select line C -> D4
constexpr uint8_t PT_OUT   = A0; // analog output -> A0

// calibration values
// open = lamp on, no ball (averaged); covered = ball sitting on that sensor
const float OPEN_CAL[8] = {22, 17, 16.5, 16, 16, 16, 16, 19};
const float COV_CAL[8]  = {975, 979, 989, 980, 983, 984, 973, 990};

// + toward servo end (ch7), 0 = beam center, 24 mm spacing (Q1 to Q8 = 168 mm, as in shawnytron/ball_balancer)
const float POS_MM[8] = {-84, -60, -36, -12, 12, 36, 60, 84};

class PtArray {
public: 
    static constexpr uint8_t N = 8;         // number of sensors in the array

    PtArray(uint8_t selA, uint8_t selB, uint8_t selC, uint8_t outPin);
    void begin();
    uint16_t readChannel(uint8_t channel); // channel in [0, N-1]
    void readAll(uint16_t (&out)[N]);      // read all channels into the provided array
    float readPositionMm(bool &valid); // returns position in mm, + toward servo end; valid=false if ball not on array
private:
    uint8_t sel_[3]; 
    uint8_t outPin_; 

};