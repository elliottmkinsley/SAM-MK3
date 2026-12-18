// Automoton Demos - Nano: procedural FAST TROT gait generator.
//
// Why this exists
// ---------------
// The saved 8-keyframe loop ("Nice_Walking") wastes most of its cycle:
//
//   frame 0  stand            <- all feet idle
//   frame 1  lift diag A
//   frame 2  reach diag A
//   frame 3  place diag A
//   frame 4  stand            <- the ONLY stance push (25 deg) happens
//   frame 5..7 same for B         on the 3->4 interpolation
//
// So per 800 ms cycle each foot pushes the body for 1/8 of the time,
// only from "reached forward" back to "neutral", and the other diagonal
// stands still while one swings.
//
// This generator is a real trot:
//   * Diagonal A (FL+BR) and diagonal B (FR+BL) are 180 deg out of phase.
//   * While one diagonal swings forward in the air, the other diagonal
//     is in STANCE sweeping backward -> the body is pushed the whole
//     time, not 1/8 of it.
//   * Stance sweeps from +fwdDeg (in front of neutral) to -backDeg
//     (behind neutral), so each step is fwd+back long instead of fwd.
//   * Smooth sinusoidal/smoothstep curves, no keyframe corners, so the
//     MG996Rs are not jerked between waypoints.
//   * Amplitude ramps in/out over ~3/4 of a cycle so start and stop do
//     not lurch the body (important on camera).
//   * Per-side stride multipliers (sideL / sideR in -1..+1) give
//     curved walking, pivot turns, and spin-in-place from one generator.
//
// Servo direction conventions (derived from the proven keyframes):
//   upper "lift" : FL +, FR -, BL +, BR -   (145 -> 180 lifts FL)
//   lower "fwd"  : FL -, FR +, BL -, BR +   (25 -> 0 reaches FL forward)
//
// Hard servo-range limits from STANDING {145,25,35,155,...}:
//   lift <= 35 deg  (FL upper 145 + 35 = 180)
//   fwd  <= 25 deg  (FL lower 25 - 25 = 0)
//   back has room (FL lower 25 + back) -- this is where the free stride
//   length comes from.
//
// MG996R reality check: ~0.16 s / 60 deg at 5 V. The swing phase must
// move the lower servo (fwd+back) deg AND lift+drop the upper inside
// (1-duty)*cycle. Below ~340 ms cycle the servos cannot keep up and
// the step just gets shorter (no extra speed, more noise).

// ------------------------------------------------------------------
// Tunable parameters (live-settable from the Walk Studio GUI, saved to
// the Nano KV store). Defaults = the "Fast" preset.
// ------------------------------------------------------------------
// (struct TrotParams lives in demo_types.h)

static const TrotParams TROT_DEFAULTS = { 440, 30.0f, 22.0f, 14.0f, 0.56f };

static const uint16_t TROT_CYCLE_MIN = 250;
static const uint16_t TROT_CYCLE_MAX = 2000;
static const float    TROT_LIFT_MAX  = 35.0f;
static const float    TROT_FWD_MAX   = 25.0f;
static const float    TROT_BACK_MAX  = 40.0f;
static const float    TROT_DUTY_MIN  = 0.50f;
static const float    TROT_DUTY_MAX  = 0.75f;

// Fraction of a cycle used to ramp amplitude 0 -> 1 (start) or 1 -> 0
// (stop). 0.75 = smooth but still snappy.
static const float    TROT_RAMP_CYCLES = 0.75f;

// Swing shaping: the foot lifts before it travels and lands after it
// arrives, so it does not scuff the floor at either end.
static const float    SWING_TRAVEL_START = 0.10f;   // of swing
static const float    SWING_TRAVEL_END   = 0.85f;   // of swing
static const float    SWING_LIFT_GAIN    = 1.25f;   // >1 = flatter top

static const char     TROT_KV_KEY[]  = "/kv/fast_trot";
static const uint32_t TROT_KV_MAGIC  = 0x54524F54UL;  // "TROT"

// Leg order inside this file: 0=FL 1=FR 2=BL 3=BR
static const int8_t TROT_UPPER_LIFT_SIGN[4] = { +1, -1, +1, -1 };
static const int8_t TROT_LOWER_FWD_SIGN[4]  = { -1, +1, -1, +1 };
static const bool   TROT_IS_LEFT[4]         = { true, false, true, false };
static const float  TROT_PHASE_OFFSET[4]    = { 0.0f, 0.5f, 0.5f, 0.0f };  // FL+BR = A

static TrotParams    g_trot           = TROT_DEFAULTS;

// ------------------------------------------------------------------
// CRAWL: four-beat walk. One leg in the air at a time, in the order
// BL -> FL -> BR -> FR, a quarter cycle apart. With stance duty >= 0.75
// three feet are always on the ground: slower than the trot but much
// steadier and more natural-looking. Same generator as the trot, only
// the per-leg phase offsets and the duty range differ. It has its own
// saved settings so the trot's saved gait is never touched.
// ------------------------------------------------------------------
static const uint8_t  GAIT_TROT  = 0;
static const uint8_t  GAIT_CRAWL = 1;

static const TrotParams CRAWL_DEFAULTS = { 1400, 25.0f, 16.0f, 12.0f, 0.80f };
static const float    CRAWL_DUTY_MIN = 0.75f;
static const float    CRAWL_DUTY_MAX = 0.90f;
// When each leg starts its swing, as a fraction of the cycle.
// Leg order FL, FR, BL, BR -> BL 0, FL 1/4, BR 2/4, FR 3/4.
static const float    CRAWL_SWING_START[4] = { 0.25f, 0.75f, 0.0f, 0.5f };

static const char     CRAWL_KV_KEY[]  = "/kv/crawl_gait";
static const char     GAIT_KV_KEY[]   = "/kv/gait_kind";
static const uint32_t GAIT_KV_MAGIC   = 0x47414954UL;  // "GAIT"

static TrotParams    g_crawl          = CRAWL_DEFAULTS;
static uint8_t       g_gaitKind       = GAIT_TROT;   // chosen in the app
static int8_t        g_gaitOverride   = -1;          // demos force the trot for spins

static uint8_t activeKind() {
  return g_gaitOverride >= 0 ? uint8_t(g_gaitOverride) : g_gaitKind;
}

// Params the generator is running with right now.
static TrotParams& activeParams() {
  return activeKind() == GAIT_CRAWL ? g_crawl : g_trot;
}
static float         g_trotPhase      = 0.0f;   // 0..1
static unsigned long g_trotLastMs     = 0;
static float         g_trotAmp        = 0.0f;   // current 0..1
static float         g_trotAmpTarget  = 0.0f;
static float         g_trotSideL      = 1.0f;   // applied (slewed)
static float         g_trotSideR      = 1.0f;
static float         g_trotSideLTgt   = 1.0f;   // requested
static float         g_trotSideRTgt   = 1.0f;

// Stride-direction changes are eased over this fraction of a cycle so
// steering / spin reversals never snap a planted foot sideways.
static const float   TROT_SIDE_SLEW_CYCLES = 0.5f;
static uint32_t      g_trotCycles     = 0;      // completed cycles (2 steps each)

static float trotClampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static float trotSmoothstep(float t) {
  t = trotClampf(t, 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

void trotSanitizeKind(TrotParams& p, uint8_t kind) {
  const float duty = p.duty;
  trotSanitize(p);
  if (kind == GAIT_CRAWL) {
    if (p.cycleMs < 600) p.cycleMs = 600;
    p.duty = isfinite(duty) ? trotClampf(duty, CRAWL_DUTY_MIN, CRAWL_DUTY_MAX) : CRAWL_DEFAULTS.duty;
  }
}

void trotSanitize(TrotParams& p) {
  if (p.cycleMs < TROT_CYCLE_MIN) p.cycleMs = TROT_CYCLE_MIN;
  if (p.cycleMs > TROT_CYCLE_MAX) p.cycleMs = TROT_CYCLE_MAX;
  p.liftDeg = isfinite(p.liftDeg) ? trotClampf(p.liftDeg, 0.0f, TROT_LIFT_MAX) : TROT_DEFAULTS.liftDeg;
  p.fwdDeg  = isfinite(p.fwdDeg)  ? trotClampf(p.fwdDeg,  0.0f, TROT_FWD_MAX)  : TROT_DEFAULTS.fwdDeg;
  p.backDeg = isfinite(p.backDeg) ? trotClampf(p.backDeg, 0.0f, TROT_BACK_MAX) : TROT_DEFAULTS.backDeg;
  p.duty    = isfinite(p.duty)    ? trotClampf(p.duty, TROT_DUTY_MIN, TROT_DUTY_MAX) : TROT_DEFAULTS.duty;
}

struct TrotKvBlob {
  uint32_t   magic;
  TrotParams params;
};

static void loadParams(const char* key, TrotParams& dst, const TrotParams& defaults, uint8_t kind) {
  TrotKvBlob blob;
  size_t actual = 0;
  const int ret = kv_get(key, &blob, sizeof(blob), &actual);
  if (ret != 0 || actual != sizeof(blob) || blob.magic != TROT_KV_MAGIC) {
    dst = defaults;
    return;
  }
  dst = blob.params;
  trotSanitizeKind(dst, kind);
}

void trotLoadFromKv() {
  loadParams(TROT_KV_KEY,  g_trot,  TROT_DEFAULTS,  GAIT_TROT);
  loadParams(CRAWL_KV_KEY, g_crawl, CRAWL_DEFAULTS, GAIT_CRAWL);
  uint32_t kindBlob[2] = {0, 0};
  size_t actual = 0;
  if (kv_get(GAIT_KV_KEY, kindBlob, sizeof(kindBlob), &actual) == 0
      && actual == sizeof(kindBlob) && kindBlob[0] == GAIT_KV_MAGIC && kindBlob[1] <= GAIT_CRAWL) {
    g_gaitKind = uint8_t(kindBlob[1]);
  }
}

// Saves the selected gait's settings AND which gait is selected.
void trotSaveToKv() {
  TrotKvBlob blob;
  blob.magic  = TROT_KV_MAGIC;
  blob.params = g_gaitKind == GAIT_CRAWL ? g_crawl : g_trot;
  kv_set(g_gaitKind == GAIT_CRAWL ? CRAWL_KV_KEY : TROT_KV_KEY, &blob, sizeof(blob), 0);
  const uint32_t kindBlob[2] = { GAIT_KV_MAGIC, g_gaitKind };
  kv_set(GAIT_KV_KEY, kindBlob, sizeof(kindBlob), 0);
}

// SET_TROT / GET_TROT edit the gait selected in the app.
void trotSetParams(const TrotParams& p) {
  TrotParams& dst = g_gaitKind == GAIT_CRAWL ? g_crawl : g_trot;
  dst = p;
  trotSanitizeKind(dst, g_gaitKind);
}

const TrotParams& trotGetParams() {
  return g_gaitKind == GAIT_CRAWL ? g_crawl : g_trot;
}

uint8_t trotGaitKind() {
  return g_gaitKind;
}

// Only while standing still: switching mid-stride would jump the legs.
bool trotSetGaitKind(uint8_t kind) {
  if (kind > GAIT_CRAWL) return false;
  if (kind == g_gaitKind) return true;
  if (!trotIsStill()) return false;
  g_gaitKind = kind;
  trotResetEngine();
  return true;
}

// Demos: -1 = use the selected gait, GAIT_TROT = force the trot (spins).
// Callers switch only while the engine is still (after trotReset()).
void trotForceKind(int8_t kind) {
  g_gaitOverride = kind;
}

// Steps per full cycle: trot = 2 (two diagonals), crawl = 4 (each leg).
uint8_t trotStepsPerCycle() {
  return activeKind() == GAIT_CRAWL ? 4 : 2;
}

// Hard reset: legs at standing, phase 0, no amplitude.
void trotReset() {
  trotResetEngine();
}

void trotResetEngine() {
  g_trotPhase     = 0.0f;
  g_trotLastMs    = 0;
  g_trotAmp       = 0.0f;
  g_trotAmpTarget = 0.0f;
  g_trotCycles    = 0;
}

// ampTarget: 1 = walk, 0 = ramp down to standing.
// sideL/sideR: stride multipliers (-1..+1). (1,1) forward, (-1,-1)
// backward, (1,-1) spin right (clockwise from above), (-1,1) spin left.
// When ampTarget is 0 the sides are ignored: the gait winds down in
// whatever direction it was already going (no sideways snap).
void trotSetDrive(float ampTarget, float sideL, float sideR) {
  g_trotAmpTarget = trotClampf(ampTarget, 0.0f, 1.0f);
  if (g_trotAmpTarget <= 0.001f) return;
  g_trotSideLTgt = trotClampf(sideL, -1.0f, 1.0f);
  g_trotSideRTgt = trotClampf(sideR, -1.0f, 1.0f);
  if (g_trotAmp <= 0.001f) {          // standing still: take it immediately
    g_trotSideL = g_trotSideLTgt;
    g_trotSideR = g_trotSideRTgt;
  }
}

bool trotIsStill() {
  return g_trotAmp <= 0.001f && g_trotAmpTarget <= 0.001f;
}

uint32_t trotCyclesCompleted() {
  return g_trotCycles;
}

// Advance the clock. cycleMs = 0 uses the tuned value; AUTO_FOLLOW
// passes a stretched value to slow down near the target.
void trotUpdate(unsigned long nowMs, uint16_t cycleMsOverride) {
  if (g_trotLastMs == 0) {
    g_trotLastMs = nowMs;
    return;
  }
  unsigned long dtMs = nowMs - g_trotLastMs;
  g_trotLastMs = nowMs;
  if (dtMs == 0) return;
  if (dtMs > 100) dtMs = 100;  // never jump more than 100 ms of gait

  const TrotParams& P = activeParams();
  const float cycle = float(cycleMsOverride ? cycleMsOverride : P.cycleMs);

  // Amplitude ramp.
  const float rampStep = float(dtMs) / (cycle * TROT_RAMP_CYCLES);
  if (g_trotAmp < g_trotAmpTarget) {
    g_trotAmp = min(g_trotAmpTarget, g_trotAmp + rampStep);
  } else if (g_trotAmp > g_trotAmpTarget) {
    g_trotAmp = max(g_trotAmpTarget, g_trotAmp - rampStep);
  }

  // Ease the stride directions toward the request.
  const float sideStep = float(dtMs) / (cycle * TROT_SIDE_SLEW_CYCLES);
  g_trotSideL += trotClampf(g_trotSideLTgt - g_trotSideL, -sideStep, sideStep);
  g_trotSideR += trotClampf(g_trotSideRTgt - g_trotSideR, -sideStep, sideStep);

  // Freeze the clock at phase 0 when fully stopped so the next start
  // always begins from the same, known foot placement.
  if (g_trotAmp <= 0.001f && g_trotAmpTarget <= 0.001f) {
    g_trotPhase = 0.0f;
    return;
  }

  g_trotPhase += float(dtMs) / cycle;
  while (g_trotPhase >= 1.0f) {
    g_trotPhase -= 1.0f;
    g_trotCycles++;
  }
}

// Writes the 8-servo leg frame for the current phase/amplitude.
void trotFrame(const float standing[8], float out[8]) {
  const TrotParams& P = activeParams();
  const bool crawl = activeKind() == GAIT_CRAWL;
  const float span = P.fwdDeg + P.backDeg;
  for (int leg = 0; leg < 4; leg++) {
    // Trot: fixed diagonal pairs. Crawl: offset so this leg's swing
    // (phase >= duty) starts at CRAWL_SWING_START[leg].
    float off = crawl ? (P.duty - CRAWL_SWING_START[leg]) : TROT_PHASE_OFFSET[leg];
    while (off < 0.0f) off += 1.0f;
    float p = g_trotPhase + off;
    while (p >= 1.0f) p -= 1.0f;

    float x;     // fore/aft in degrees, + = forward
    float lift;  // 0..1
    if (p < P.duty) {
      // Stance: constant-speed sweep front -> back (no foot slip).
      const float u = p / P.duty;
      x    = P.fwdDeg - span * u;
      lift = 0.0f;
    } else {
      // Swing: lift, travel back -> front, land.
      const float s = (p - P.duty) / (1.0f - P.duty);
      const float travel = trotSmoothstep((s - SWING_TRAVEL_START)
                                          / (SWING_TRAVEL_END - SWING_TRAVEL_START));
      x    = -P.backDeg + span * travel;
      lift = trotClampf(SWING_LIFT_GAIN * sinf(PI * s), 0.0f, 1.0f);
    }

    const float side = TROT_IS_LEFT[leg] ? g_trotSideL : g_trotSideR;
    x    *= g_trotAmp * side;
    lift *= g_trotAmp;

    const int ui = leg * 2;
    const int li = ui + 1;
    float u = standing[ui] + TROT_UPPER_LIFT_SIGN[leg] * lift * P.liftDeg;
    float l = standing[li] + TROT_LOWER_FWD_SIGN[leg] * x;
    out[ui] = trotClampf(u, 0.0f, 180.0f);
    out[li] = trotClampf(l, 0.0f, 180.0f);
  }
}
