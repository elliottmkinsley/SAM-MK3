#ifndef MOTOR_POSITIONS_H
#define MOTOR_POSITIONS_H

// V2 robot frames are 9 values: 8 legs + 1 neck.
// Order: FL_u, FL_l, FR_u, FR_l, BL_u, BL_l, BR_u, BR_l, NECK
//
// Leg values are inherited verbatim from the calibration GUI's
// MotorPositions.h. The neck value is added as the 9th element.
//
// NECK = 95 deg is the V1 "forward-and-quiet" neutral. It is offset
// off the mechanical 90 deg null to silence the cheap analog servo's
// idle hunt (see Automoton_V1/Uno/main/main.ino NECK_CENTER comment).

const float initialHomePositions[9] = { 180,  0,  0, 180, 180,  0,  0, 180, 95 };

const float homePositions[9]        = { 145, 25, 35, 155, 145, 25, 35, 155, 95 };

// The legacy gallop-gait constants from the calibration GUI's
// MotorPositions.h are NOT used at runtime in V2 -- the Nano owns the
// gait and streams every frame down. Kept here, padded with NECK=95,
// purely for reference when bench-bringing up the Uno alone.

const int gallopPhase1[9] = {180, 25, 35, 155, 145, 25,  0, 155, 95};
const int gallopPhase2[9] = {180,  0, 35, 155, 145, 25,  0, 180, 95};
const int gallopPhase3[9] = {145,  0, 35, 155, 145, 25, 35, 180, 95};
const int gallopPhase4[9] = {145, 25,  0, 155, 180, 25, 35, 155, 95};
const int gallopPhase5[9] = {145, 25,  0, 180, 180,  0, 35, 155, 95};
const int gallopPhase6[9] = {145, 25, 35, 180, 145,  0, 35, 155, 95};

#endif
