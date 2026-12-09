// Mode menu over Serial (115200 baud).
//   1                    3 cycles of 1 s buzz, repeating
//   2                    2 cycles of 1.5 s buzz, repeating
//   3                    1 cycle of 3 s buzz, repeating
//                        (each cycle is followed by a short pause, and each
//                        set of cycles by a longer one; see the timings below)
//   4                    continuous buzz that adjusts its own strength to
//                        hold the target amplitude (needs the LSM6DSOX)
//   s                    re-run the resonance sweep (when nothing is running)
//   v + 0-100 + Enter    set strength in percent, e.g. v60 (works any time)
//   a + um + Enter       target amplitude for mode 4, micrometres
//                        peak-to-peak, e.g. a80
//   + / -                strength up / down by 10% (works any time)
//   r / e                start / end recording: streams every raw accelerometer
//                        sample as @RAW lines (works any time, motor on or off)
// Any other key ends the running mode and returns to this menu.
//
// Maximum-amplitude build: the frequency is not adjustable. At start-up a
// resonance sweep (resonance_sweep.cpp) measures, with the accelerometer,
// which drive moves the device the most, and every buzz uses that. Strength
// starts at 100%; the voltage limits in motor_init.cpp set what 100% means.
// While a mode runs, the LSM6DSOX (if connected) streams @ACC / @WAV readings.

#include <Arduino.h>
#include "motor_init.h"
#include "motor_effects.h"
#include "accel_meter.h"
#include "resonance_sweep.h"

// ---- Timing for the modes (tweak to taste) ----
// Modes 1-3 buzz at the drive found by the resonance sweep, in cycles.
struct CycleMode { uint16_t onMs; uint8_t cycles; };
const CycleMode CYCLE_MODES[3] = {
  {1000, 3},                            // mode 1: 3 cycles of 1 s
  {1500, 2},                            // mode 2: 2 cycles of 1.5 s
  {3000, 1},                            // mode 3: 1 cycle of 3 s
};
const uint16_t CYCLE_PAUSE_MS = 200;    // gap between cycles in a set
const uint16_t SET_PAUSE_MS   = 100;    // gap between modes (and before a set repeats)

// ---- Amplitude ----
const uint16_t START_TARGET_UM = 80;    // mode 4 target, micrometres peak-to-peak
const float    SATURATION_G    = 15.5f; // accelerometer tops out at 16 g

uint16_t targetUm = START_TARGET_UM;

// ---- Strength ----
const uint8_t START_STRENGTH = 100;     // percent, at power-up
const uint8_t STRENGTH_STEP  = 10;      // percent, for + and -

uint8_t strengthPct = START_STRENGTH;
bool buzzActive = false;                // true while a mode wants a continuous buzz

void printMenu();

// ---- Strength helpers ----

// The driver's real-time scale runs 0-127.
uint8_t buzzLevel() {
  return (uint8_t)((strengthPct * 127 + 50) / 100);
}

void buzzOn() {
  buzzActive = true;
  if (strengthPct > 0) startBuzz(buzzLevel());
  else stopMotor();
}

void buzzOff() {
  buzzActive = false;
  stopMotor();
}

void setStrength(int pct) {
  strengthPct = (uint8_t)constrain(pct, 0, 100);
  if (buzzActive) buzzOn();               // apply straight away if buzzing
  Serial.print("Strength: ");
  Serial.print(strengthPct);
  Serial.println("%");
  Serial.print("@STR ");                  // for the control panel
  Serial.println(strengthPct);
}

// Runs the sweep and makes its result the buzz frequency.
void runSweep() {
  float hz = setDriveFrequency(findBestDrive());
  Serial.print("@FREQ ");                 // for the control panel (0 = closed loop)
  Serial.println(hz, 1);
}

void setTarget(int um) {
  targetUm = (uint16_t)constrain(um, 1, 2000);
  Serial.print("Target amplitude: ");
  Serial.print(targetUm);
  Serial.println(" um");
}

// ---- Keystrokes ----

char numberCmd = 0;                     // 'v' or 'a' while a number is typed
String numberDigits;

// Reads whatever has been typed. Strength commands are handled here and
// never interrupt a mode. Returns:
//   'x'        stop the running mode (any other key while running)
//   '1'-'4'    start that mode (only when nothing is running)
//   's'        re-run the resonance sweep (only when nothing is running)
//   0          nothing to do
char processInput(bool running) {
  while (Serial.available()) {
    char c = Serial.read();

    if (numberCmd) {
      if (c >= '0' && c <= '9') {
        if (numberDigits.length() < 4) numberDigits += c;
        continue;
      }
      char cmd = numberCmd;
      numberCmd = 0;
      if (c == '\r' || c == '\n') {
        if (numberDigits.length() == 0) {
          Serial.println("Type the letter, a number, then Enter (e.g. v60, a80).");
        } else {
          int n = numberDigits.toInt();
          if (cmd == 'v') setStrength(n);
          if (cmd == 'a') setTarget(n);
        }
        continue;
      }
      // anything else cancels the number entry and is handled below
    }

    if (c == '\r' || c == '\n') continue;
    if (c == 'v' || c == 'V') { numberCmd = 'v'; numberDigits = ""; continue; }
    if (c == 'a' || c == 'A') { numberCmd = 'a'; numberDigits = ""; continue; }
    if (c == '+' || c == '=') { setStrength(strengthPct + STRENGTH_STEP); continue; }
    if (c == '-' || c == '_') { setStrength((int)strengthPct - STRENGTH_STEP); continue; }
    if (c == 'r' || c == 'R') { accelStreamStart(); continue; }
    if (c == 'e' || c == 'E') { accelStreamStop(); continue; }

    if (running) return 'x';
    if (c >= '1' && c <= '4') return c;
    if (c == 's' || c == 'S') return 's';
    if (c == ' ') continue;

    Serial.print("Unknown command: ");
    Serial.println(c);
    printMenu();
  }
  return 0;
}

bool stopRequested() {
  return processInput(true) == 'x';
}

// Waits ms milliseconds. Returns false if the mode should stop.
bool waitOrAbort(uint16_t ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (stopRequested()) return false;
    accelIdle(5);
  }
  return true;
}

// ---- Modes ----

// Buzzes onMs, pauses, `cycles` times, then pauses longer and repeats.
void modeCycles(const CycleMode &m) {
  while (true) {
    for (uint8_t k = 1; k <= m.cycles; k++) {
      Serial.print("@CYC ");              // for the control panel: cycle k of n
      Serial.print(k); Serial.print(' '); Serial.println(m.cycles);
      buzzOn();
      if (!waitOrAbort(m.onMs)) return;
      buzzOff();
      if (!waitOrAbort(k < m.cycles ? CYCLE_PAUSE_MS : SET_PAUSE_MS)) return;
    }
  }
}

// Buzzes at the set frequency and nudges the strength after each
// accelerometer reading until the measured amplitude reaches the target.
void modeHoldAmplitude() {
  AccelReading r;
  buzzOn();
  uint32_t waitFor = 2;                   // readings to skip after a change
  uint32_t lastSeq = 0;
  bool warnedMax = false, warnedSat = false;

  while (!stopRequested()) {
    accelIdle(5);
    if (!accelLatest(r)) {
      if (lastSeq == 0 && millis() % 3000 < 5)
        Serial.println("Waiting for the accelerometer (mode 4 needs it)...");
      continue;
    }
    if (r.seq == lastSeq) continue;
    lastSeq = r.seq;
    if (waitFor) { waitFor--; continue; } // first reading after a change is mixed

    if (r.maxG >= SATURATION_G && !warnedSat) {
      Serial.println("Warning: accelerometer is at its 16 g limit, so the amplitude");
      Serial.println("reading is too low. Lower the frequency or the target.");
      warnedSat = true;
    }

    float disp = r.dispFUm;               // main frequency only: ignores rattle
    float err = (disp - targetUm) / targetUm;
    if (fabsf(err) < 0.05f) continue;       // within 5%: leave it alone

    int pct = strengthPct;
    if (disp < 1.0f) pct += 10;             // nothing measurable yet: step up
    else {
      // Amplitude is roughly proportional to drive; move 70% of the way there.
      float want = strengthPct * (1 + 0.7f * ((targetUm / disp) - 1));
      pct = (int)lroundf(want);
      if (pct == strengthPct) pct += (disp < targetUm) ? 1 : -1;
    }
    pct = constrain(pct, 1, 100);

    if (pct == strengthPct) {
      if (strengthPct == 100 && !warnedMax) {
        Serial.print("Full strength only reaches ");
        Serial.print(disp, 1);
        Serial.print(" um at ");
        Serial.print(r.freq, 0);
        Serial.println(" Hz. Try a frequency nearer resonance (f0), a higher");
        Serial.println("LRA_PEAK_V / supply voltage, or a lighter mount.");
        warnedMax = true;
      }
      continue;
    }
    warnedMax = false;
    setStrength(pct);
    waitFor = 1;
  }
}

// ---- Menu ----

void printMenu() {
  Serial.println();
  Serial.print("Strength: ");
  Serial.print(strengthPct);
  Serial.println("%   (v + number + Enter to set, e.g. v60; + / - to step)");
  float f = driveFrequency();
  Serial.print("Drive: ");
  if (f == 0) Serial.print("closed loop, tracking resonance");
  else { Serial.print("open loop at "); Serial.print(f, 1); Serial.print(" Hz"); }
  if (bestDispUm() > 0) {
    Serial.print(" (sweep: ");
    Serial.print(bestDispUm(), 1);
    Serial.print(" um p-p at ");
    Serial.print(resonanceHz(), 1);
    Serial.print(" Hz)");
  }
  Serial.println("   (s to re-run the sweep)");
  Serial.print("Target amplitude: ");
  Serial.print(targetUm);
  Serial.println(" um p-p   (a + number + Enter)");
  Serial.println("Select a mode (any other key stops it):");
  Serial.println("  1  3 cycles x 1 s (repeating)");
  Serial.println("  2  2 cycles x 1.5 s (repeating)");
  Serial.println("  3  1 cycle x 3 s (repeating)");
  Serial.println("  4  Hold target amplitude (auto strength, needs accelerometer)");
  Serial.println("r / e  start / end recording the accelerometer");
}

void runMode(char c) {
  Serial.print("Running mode ");
  Serial.print(c);
  Serial.println(". Press any key to stop.");

  accelStart();
  switch (c) {
    case '1':
    case '2':
    case '3': modeCycles(CYCLE_MODES[c - '1']); break;
    case '4': modeHoldAmplitude();  break;
  }
  accelStop();

  buzzOff();
  Serial.println("Stopped.");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) delay(10);

  if (!initMotor()) {
    while (true) delay(1000);
  }
  Serial.println("DRV2605L ready.");
  initAccel();
  runSweep();
  Serial.print("@STR ");
  Serial.println(strengthPct);
  printMenu();
}

void loop() {
  accelService();                       // keeps recording while idle
  char c = processInput(false);
  if (c >= '1' && c <= '4') {
    runMode(c);
    printMenu();
  } else if (c == 's') {
    runSweep();
    printMenu();
  }
}
