#pragma once
#include <Arduino.h>

// Temperature sensing: an NTC thermistor and/or an RTD (YAGEO Nexensos M310),
// each read through a voltage divider on an analog pin, or the RTD through an
// Adafruit MAX31865 breakout. Call initThermistor() once in setup().

// ================== RTD HARDWARE SELECT ==================
// Uncomment to read the RTD through an Adafruit MAX31865 breakout (recommended).
// Leave commented to read the RTD through a voltage divider on RTD_PIN.
// #define USE_MAX31865

// ================== SHARED ==================
const float ADC_MAX   = 4095.0;  // 12-bit ADC
const int   N_SAMPLES = 64;      // readings averaged per measurement

// ================== NTC THERMISTOR ==================
const int   NTC_PIN       = A0;
const float NTC_R_FIXED   = 4700.0;   // measure yours with a multimeter (same resistor as the RTD)
const float NTC_R_NOMINAL = 10000.0;  // thermistor resistance at 25 °C
const float NTC_BETA      = 3892.0;   // from the thermistor's datasheet
const float NTC_T_NOMINAL = 298.15;   // 25 °C in Kelvin

// ================== RTD (YAGEO Nexensos M310) ==================
const float RTD_R0 = 100.0;           // 100 for Pt100, 1000 for Pt1000 (resistance at 0 °C)
const float CVD_A  = 3.9083e-3;       // IEC 60751 Callendar-Van Dusen coefficients
const float CVD_B  = -5.775e-7;

#ifdef USE_MAX31865
const int   MAX_CS   = 10;            // chip-select pin, hardware SPI for the rest
const float MAX_RREF = 430.0;         // reference resistor on the board: 430 (Pt100) or 4300 (Pt1000)
#else
const int   RTD_PIN     = A0;         // same pin as the NTC: connect one sensor at a time
const float RTD_R_FIXED = 4700.0;     // measure yours. 4.7k keeps Pt100 current ~0.7 mA at 3.3 V
                                      // (datasheet: 0.3-1 mA for Pt100). Coarse (~few °C per ADC
                                      // step); use the MAX31865 for real accuracy.
#endif

// ================== MENU STATE (for the text menu below) ==================
enum ThermistorMode { MODE_NTC, MODE_RTD, MODE_BOTH };
extern ThermistorMode thermistorMode; // starts in NTC mode
extern bool useFahrenheit;            // printReading() units
extern bool debugRaw;                 // print raw ADC + resistance (toggle with 'd')

// ---- Setup ----
// Sets the ADC to 12 bits (and starts the MAX31865 if used).
void initThermistor();

// ---- Readings ----
float readAdcAvg(int pin);                         // average of N_SAMPLES analogRead()s
float dividerResistance(float raw, float rFixed);  // sensor on the GND side; NAN if open/shorted
float readNtcC();                                  // NTC temperature in °C, NAN on error
float rtdResistanceToC(float r);                   // Callendar-Van Dusen inverse, NAN if invalid
float readRtdC();                                  // RTD temperature in °C, NAN on error

// ---- Text output (standalone thermistor menu; not used by main.cpp) ----
void printReading(const char *label, float c);           // Teleplot ">label:value"
void printDebug(const char *label, int pin, float rFixed);
void printThermistorMenu();
void handleThermistorSerial();                            // reads the 1/2/3/c/f/d/m keys
