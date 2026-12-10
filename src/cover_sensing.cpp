// Cover sensing. See cover_sensing.h.

#include <Arduino.h>
#include "cover_sensing.h"

// here this is pin D5 (digital 5)
const int coverPin = 5;   // external linkage via the extern declaration in the header

bool coverSensingEnabled = false;

bool previousCoverState = false;
bool firstReading = true;

// Initialize cover sensor
void setupCoverSensor() {
    pinMode(coverPin, INPUT_PULLUP);
}

// Check if cover is detected
bool isCoverDetected() {
    // LOW = pressed, HIGH = not pressed
    return digitalRead(coverPin) == LOW;
}

bool coverAllowsMotor() {
    return !coverSensingEnabled || isCoverDetected();
}

// Print cover status when it changes
void updateCoverSensor() {
    bool coverDetected = isCoverDetected();

    if (firstReading || coverDetected != previousCoverState) {
        if (coverDetected) {
            Serial.println("Cover Detected");
        } else {
            Serial.println("Cover Not Detected");
        }

        previousCoverState = coverDetected;
        firstReading = false;
    }
}
