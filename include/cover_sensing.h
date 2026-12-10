#pragma once
#include <Arduino.h>

// Cover sensing: a switch from pin D5 to GND, read with the internal pull-up.
// LOW (switch closed) = cover present. Call setupCoverSensor() once in setup().

extern const int coverPin;      // D5 (digital 5)

// Cover sensing on/off (starts off). On: nothing vibrates without the cover.
// Off: the cover is ignored and everything runs as normal.
extern bool coverSensingEnabled;

// Sets coverPin to INPUT_PULLUP.
void setupCoverSensor();

// True while the cover is detected (pin pulled LOW).
bool isCoverDetected();

// True if the motor may run: cover sensing off, or the cover detected.
bool coverAllowsMotor();

// Prints "Cover Detected" / "Cover Not Detected" when the state changes
// (standalone text output; not used by main.cpp).
void updateCoverSensor();
