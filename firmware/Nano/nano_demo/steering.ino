// Automoton V2 - Nano: vision-driven steering controller.
//
// Closes the loop "where the neck is pointing -> how hard to steer
// the body." Reads neck.ino's `commandedNeckAngle` and produces a
// continuous `turn_gain` in [-1, +1], which steering blend math then
// applies to every gait frame so the body curves toward the iPad.
//
// Math (mirrors the desktop calibration GUI's `apply_turn_profile()`
// in Walking calibration GUI/qt_recording_nano.py, lines 589..606):
//
//   heading_err_deg = commandedNeckAngle - NECK_CENTER
//                     (positive = neck panned right = iPad to the right)
//   turn_gain_raw   = clamp(heading_err_deg / TURN_GAIN_SPAN_DEG, -1, +1)
//                     scaled by TURN_SIGN
//   turn_gain       = TURN_GAIN_LPF_ALPHA * raw + (1 - alpha) * turn_gain
//                     (small deadband + low-pass)
//
//   outer_scale     = 1 + 0.6 * |turn_gain|
//   inner_scale     = max(0, 1 - 0.6 * |turn_gain|)
//   For turn_gain > 0 (right turn): left side = outer, right side = inner
//   For turn_gain < 0 (left  turn): right side = outer, left side = inner
//   Left side  = indices {0,1,4,5} (FL + BL)
//   Right side = indices {2,3,6,7} (FR + BR)
//
//   For every channel i:
//     new[i] = STANDING[i] + (base[i] - STANDING[i]) * scale_for(i)
//
// The pivot point is STANDING. The base frame comes from the
// calibrated savedStraightFrames in main.ino.
//
// Sign convention (validated on floor test 2026-06-26): the robot
// curved AWAY from the iPad with TURN_SIGN = +1, so TURN_SIGN is now
// -1. With neck panned LEFT (iPad to robot's left): commandedNeckAngle
// < NECK_CENTER -> heading_err_deg < 0 -> raw < 0 -> after *-1,
// turn_gain > 0 -> right turn semantics -> left side outer, right side
// inner -> body curves to the LEFT, toward the iPad. Correct.
//
// Speed (validated same session): TURN_GAIN_SPAN_DEG was 30 deg, which
// made the body curve too gently. Lowered to 15 deg, which doubles the
// turn_gain produced per degree of neck offset, i.e. the robot reaches
// full-lock turn at half the neck excursion. If still not aggressive
// enough, lower SPAN further (10 or even 7.5) before touching the 0.6
// coefficient inside applyTurnProfileV2().

static const float TURN_GAIN_SPAN_DEG     = 15.0f;
static const float TURN_GAIN_LPF_ALPHA    = 0.3f;
static const float TURN_GAIN_DEADBAND_DEG = 5.0f;
static const int   TURN_SIGN              = -1;

// Used by applyTurnProfileV2() to know how big each leg's
// scaling-pivot is. Mirror of STANDING_POSITION in main.ino -- I
// don't reference main.ino's array here to avoid surprising the
// reader with a cross-file extern; the Arduino IDE concatenates
// every .ino so any `static const` declared in main.ino is visible
// to this file too. We pass STANDING in via the function signature
// to keep this file a pure-math module with no globals.

// File-scope LPF state. Held across calls so `turn_gain` is sticky
// between gait frames (the gait engine calls computeTurnGain() at
// most once per gait phase advance, but it could call more often
// without breaking anything).
static float g_turn_gain = 0.0f;

// Override hook for the lost-target pivot recovery in main.ino. When
// active, computeTurnGain() ignores its neck-angle input and returns
// the override value, while keeping g_turn_gain pinned to the override
// so the LPF picks up smoothly from there once the override clears
// (no transient on lock-restore). Added 2026-06-26 as part of the
// spatial intelligence pack.
static bool  g_turn_gain_override_active = false;
static float g_turn_gain_override_value  = 0.0f;

void setTurnGainOverride(float value) {
  if (value >  1.0f) value =  1.0f;
  if (value < -1.0f) value = -1.0f;
  g_turn_gain_override_active = true;
  g_turn_gain_override_value  = value;
}

void clearTurnGainOverride() {
  g_turn_gain_override_active = false;
}

float computeTurnGain(float commandedNeckAngleDeg) {
  if (g_turn_gain_override_active) {
    g_turn_gain = g_turn_gain_override_value;
    return g_turn_gain;
  }

  const float headingErrDeg = commandedNeckAngleDeg - 95.0f;  // NECK_CENTER

  // Deadband. Inside +/- TURN_GAIN_DEADBAND_DEG we hold turn_gain at
  // its low-pass value (NOT slammed to 0) so the gait doesn't get a
  // first-derivative discontinuity when the neck wanders in and out
  // of the deadband. The deadband only kills NEW excitation.
  float rawDeg = headingErrDeg;
  if (rawDeg >  TURN_GAIN_DEADBAND_DEG) {
    rawDeg -= TURN_GAIN_DEADBAND_DEG;
  } else if (rawDeg < -TURN_GAIN_DEADBAND_DEG) {
    rawDeg += TURN_GAIN_DEADBAND_DEG;
  } else {
    rawDeg = 0.0f;
  }

  float raw = rawDeg / TURN_GAIN_SPAN_DEG;
  if (raw >  1.0f) raw =  1.0f;
  if (raw < -1.0f) raw = -1.0f;
  raw *= (float)TURN_SIGN;

  g_turn_gain = TURN_GAIN_LPF_ALPHA * raw
              + (1.0f - TURN_GAIN_LPF_ALPHA) * g_turn_gain;

  return g_turn_gain;
}

void resetTurnGain() {
  g_turn_gain = 0.0f;
  g_turn_gain_override_active = false;
}

// Pure transform: take a calibrated `baseFrame` (8 leg angles in
// canonical order) and a `turnGain` in [-1, +1], write the steered
// frame into `outFrame`. STANDING is the pivot.
void applyTurnProfileV2(const float baseFrame[8],
                        const float standing[8],
                        float turnGain,
                        float outFrame[8]) {
  float absGain = turnGain < 0.0f ? -turnGain : turnGain;
  if (absGain > 1.0f) absGain = 1.0f;

  const float outerScale = 1.0f + 0.6f * absGain;
  float innerScale = 1.0f - 0.6f * absGain;
  if (innerScale < 0.0f) innerScale = 0.0f;

  // turnGain > 0 -> right turn -> left  side outer, right side inner
  // turnGain < 0 -> left  turn -> right side outer, left  side inner
  const float leftSideScale  = (turnGain >= 0.0f) ? outerScale : innerScale;
  const float rightSideScale = (turnGain >= 0.0f) ? innerScale : outerScale;

  for (int i = 0; i < 8; i++) {
    const bool isLeftSide = (i == 0 || i == 1 || i == 4 || i == 5);
    const float scale = isLeftSide ? leftSideScale : rightSideScale;
    const float delta = baseFrame[i] - standing[i];
    float v = standing[i] + delta * scale;
    if (v <   0.0f) v =   0.0f;
    if (v > 180.0f) v = 180.0f;
    outFrame[i] = v;
  }
}

// For USB CDC debug printing.
float currentTurnGain() {
  return g_turn_gain;
}
