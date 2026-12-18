#ifndef MY_HELPERS_H
#define MY_HELPERS_H

// Automoton V2 - Uno helpers.
//
// Differences from the calibration GUI's Self Balance Uno helper:
//   - 9 servos instead of 8 (8 legs + 1 neck). NECK is index 8.
//   - <IRremote.hpp> removed. V2 is fully autonomous; the Nano
//     decides modes from the Nicla feed, not from a remote button.
//     Stripping the include also drops the IR_PIN + decode_results
//     globals, which matters because IRremote pulls in a non-trivial
//     ISR + ~3 KB of flash that we no longer need.

#include <Arduino.h>
#include <Servo.h>
#include "motorUtilities.h"

// 9 servos: 8 leg + 1 neck. Indices 0..7 are legs in the canonical
// order (FL_u, FL_l, FR_u, FR_l, BL_u, BL_l, BR_u, BR_l). Index 8 is
// the neck servo. Defined here so every .ino in the sketch sees it.
Servo servos[9];

// Mode numbers kept in lockstep with the Nano firmware. The Uno does
// not switch on these directly any more (the Nano resolves the mode
// and sends an already-mixed servo frame), but having them here keeps
// any future Uno-side print/debug consistent with the rest of the
// stack and matches the constants in the desktop GUI's
// `nano_tune_client.py`.
static const int HOME_MODE            = 0;
static const int STANDING_MODE        = 1;
static const int STRAIGHT_LOOP_MODE   = 2;
static const int RIGHT_LOOP_MODE      = 3;
static const int LEFT_LOOP_MODE       = 4;
static const int DESKTOP_BALANCE_MODE = 5;
static const int AUTO_FOLLOW_MODE     = 6;

// Pin map. 0..7 = legs (identical to Walking calibration GUI Self
// Balance Uno). Index 8 = neck servo on D3, same wire location used
// by Automoton V1's `Uno/main/main.ino NECK_PIN`.
const int servoPins[9] = { 4, 5, 6, 7, 8, 9, 10, 11, 3 };

// Forward decl. `targetInRange` is implemented in `main.ino`.
bool targetInRange(float target[]);

// `moveRobot` is implemented in `main.ino`. Writes index 0..7 to legs
// and index 8 to neck.
void moveRobot(Servo (&servos)[9], float destinationPositions[]);

#endif
