#pragma once
#include <Arduino.h>

// Cover sensing: a switch from pin D5 to GND, read with the internal pull-up.
// LOW (switch closed) = cover present. Call setupCoverSensor() once in setup().

extern const int coverPin;      // D5 (digital 5)

// Sets coverPin to INPUT_PULLUP.
void setupCoverSensor();

// True while the cover is detected (pin pulled LOW).
bool isCoverDetected();

// Prints "Cover Detected" / "Cover Not Detected" when the state changes
// (standalone text output; not used by main.cpp).
void updateCoverSensor();
