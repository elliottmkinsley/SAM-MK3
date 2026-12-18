// Automoton V2 - Uno firmware.
//
// Role: dumb 9-servo writer. The Nano is the brain.
//
// Reads 9-value frames (8 leg floats + 1 neck byte) from the Nano on
// the hardware UART (`Serial`, RX0/TX0). Writes them to 9 attached
// servos. That is the entire job.
//
// Differences vs the calibration GUI's Self Balance Uno:
//   - 9 servos instead of 8 (neck added on D3, same wire location
//     Automoton V1 used).
//   - <IRremote.hpp> dependency removed; V2 has no IR remote. The
//     Nano resolves modes autonomously from the Nicla vision feed.
//     The Uno -> Nano "remote mode" wire (`sendModeToNano`) is also
//     gone.
//
// Differences vs Automoton V1's Uno:
//   - Walking is no longer hard-coded here. The Nano streams the
//     calibrated gait frame-by-frame and the Uno just writes pins.
//   - Neck PD lives on the Nano now; the Uno just receives the final
//     commanded neck angle and writes it like any other servo.

#include "mainHelper.h"
#include "MotorPositions.h"

void setup() {
  if (!setupSerial()) {
    while (1) { }
  }

  pinMode(LED_BUILTIN, OUTPUT);

  for (int i = 0; i < 9; i++) {
    servos[i].attach(servoPins[i]);
  }

  // Start at the safe home pose (legs flat + neck centered) so the
  // very first frame from the Nano interpolates from a known place.
  moveRobot(servos, (float*)initialHomePositions);
}

// Per-channel command cache. Compare rounded Servo commands, not raw
// floats: the old `fabs(delta) > 1.0` rule silently ignored an exact
// one-degree balance correction and made standing response feel soft.
static float lastTarget[9] = { 0 };

void loop() {
  // Visual "I am alive" blink so we can tell at a glance whether the
  // Uno's main loop is running.
  digitalWrite(LED_BUILTIN, millis() & 512 ? HIGH : LOW);

  float* target = receiveRobotValues();

  if (target != nullptr && targetInRange(target)) {
    bool changed = false;

    for (int i = 0; i < 9; i++) {
      if ((int)round(target[i]) != (int)round(lastTarget[i])) {
        changed = true;
        break;
      }
    }

    if (changed) {
      moveRobot(servos, target);
      for (int i = 0; i < 9; i++) {
        lastTarget[i] = target[i];
      }
    }
  }
}

// Sanity gate on the incoming frame. Same check as the calibration
// GUI's Self Balance Uno, extended to 9 channels (the neck must also
// land in 0..180). Anything out of range is dropped silently -- the
// previous frame stays in effect.
bool targetInRange(float target[]) {
  for (int i = 0; i < 9; i++) {
    if (target[i] < 0 || target[i] > 180) return false;
    if (!isfinite(target[i]))            return false;
  }
  return true;
}

void moveRobot(Servo (&servos)[9], float destinationPositions[]) {
  for (int i = 0; i < 9; i++) {
    int cmd = (int)round(destinationPositions[i]);
    servos[i].write(cmd);
  }
}
