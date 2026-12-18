// Automoton Demos - Nano: scripted demo choreography for filming.
//
// DEMO 1 "SEEK"  (mode 8) -- fake detection, no target needed:
//   stand -> RED scan: neck looks left/right several times (body leans
//   with the head) -> neck snaps to centre, double-take, red/green
//   flicker ("got it!") -> GREEN lock -> fast-trot straight for
//   DEMO_WALK_STEPS steps -> stop -> dog sit -> BLUE flash + happy
//   head wag.
//
// DEMO 2 "TRICKS" (mode 9):
//   hello head-shake (purple) -> play bow + butt wiggle -> gyro-measured
//   360 spin right -> 360 spin left (cyan) -> body hula circles
//   (rainbow) -> IMU level-hold showcase (green = level, red = tilted)
//   -> dog sit + paw shake (yellow) -> blue finale.
//
// ACTIONS (modes 10-15, one tap in the iPad app, then back to standing):
//   10/11 spin 360 clockwise / counter-clockwise (gyro-measured)
//   12    shake: sit and offer a paw
//   13    sit (holds until you choose something else)
//   14    quick search: turn in 60 deg steps, level the body and look
//         around at each stop; on a real vision lock it turns to face
//         the iPad and keeps watching it (no walking)
//   15    balance: lift two diagonal legs and hold with the IMU; as soon
//         as it starts tipping it puts them down again
//
// Every number worth tuning on the bench is a constant at the top of
// this file. Anything marked BENCH is a first-pass guess that has not
// yet been seen on the real robot.
//
// Integration (nano_demo.ino):
//   * demoStart(mode, now) on entering mode 8/9
//   * demoUpdate(now, legs) once per loop from getMotorValues(); also
//     writes commandedNeckAngle and the LED scene
//   * demoWantsBalance() gates the IMU PD (only the level-hold segment)

// ======================= Global demo options =======================
static const unsigned long DEMO_START_DELAY_MS = 3000;  // time to hit "record"
static const bool          DEMO_LOOP           = false; // true = repeat forever
static const float         DEMO_NECK_CENTER    = 95.0f; // = neck.ino NECK_CENTER
static const float         DEMO_NECK_MIN       = 5.0f;
static const float         DEMO_NECK_MAX       = 175.0f;

// ========================= DEMO 1: SEEK ============================
static const int           SCAN_SWEEPS         = 3;      // left+right pairs
static const float         SCAN_HALF_RANGE     = 70.0f;  // deg each side of centre
static const float         SCAN_RATE_DPS       = 110.0f; // head speed while scanning
static const unsigned long SCAN_DWELL_MS       = 280;    // "looking" pause at each end
static const float         SCAN_BODY_LEAN      = 4.0f;   // BENCH: body roll with head, 0 = off
static const float         NOTICE_SNAP_DPS     = 260.0f; // whip back to centre
static const float         DOUBLE_TAKE_DEG     = 12.0f;
static const float         PERK_PITCH          = 5.0f;   // BENCH: chest-up "alert" pose
static const unsigned long LOCKED_PAUSE_MS     = 600;
static const int           DEMO_WALK_STEPS     = 12;     // 2 steps per trot cycle
static const unsigned long SIT_BLEND_MS        = 700;
static const unsigned long FOUND_HOLD_MS       = 10000;  // blue flashing before loop/hold

// ======================== DEMO 2: TRICKS ===========================
// Gyro sign conventions -- BENCH. SPIN_YAW_SIGN makes the integrated
// yaw positive while spinning "right" (left legs forward, right legs
// back). If the chicken-head segment keeps turning past its target
// (each move has a 5 s timeout), flip SPIN_YAW_SIGN. If the head turns
// WITH the body instead of against it, flip NECK_YAW_SIGN. The 360
// spins use |yaw| so they work either way.
static const int           SPIN_YAW_SIGN       = +1;
static const int           NECK_YAW_SIGN       = -1;

static const float         SPIN_TARGET_DEG     = 360.0f;
static const float         SPIN_STOP_LEAD_DEG  = 25.0f;   // ramp-down coasts ~this far
static const float         SPIN_STRIDE         = 0.85f;
static const unsigned long SPIN_TIMEOUT_MS     = 9000;
static const float         HULA_AMPLITUDE      = 8.0f;    // BENCH: servo-deg tilt mix
static const unsigned long HULA_PERIOD_MS      = 1600;
static const int           HULA_LAPS           = 3;
static const unsigned long LEVEL_HOLD_MS       = 6000;    // 0 = skip segment
static const float         LEVEL_OK_DEG        = 3.0f;
static const float         BOW_WIGGLE_DEG      = 7.0f;    // BENCH
static const unsigned long BOW_WIGGLE_MS       = 1600;
static const float         WAVE_LIFT_DEG       = 40.0f;   // BENCH: FR upper lift for the paw (was 30)
static const float         WAVE_REACH_DEG      = 20.0f;   // BENCH: paw pushed forward (was 8)
static const float         WAVE_AMP_DEG        = 14.0f;
static const float         WAVE_HZ             = 2.5f;
static const int           WAVE_COUNT          = 3;

// ======================== ACTIONS (10-15) ==========================
static const unsigned long ACTION_CAL_MS       = 600;     // still time to learn the gyro bias
// Quick search
static const float         SEARCH_STEP_DEG     = 60.0f;   // body turn between looks
static const float         SEARCH_STOP_LEAD_DEG = 12.0f;  // trot coasts ~this far after stop
static const float         SEARCH_STRIDE       = 0.75f;
static const int           SEARCH_STEPS        = 6;       // 6 x 60 = one full turn
static const unsigned long SEARCH_LOOK_MS      = 900;     // level + look at each stop
static const float         SEARCH_FACE_TOL_DEG = 12.0f;   // "facing it" when the neck is this centred
static const float         SEARCH_FACE_STRIDE  = 0.55f;
// BENCH: which way to turn so the body follows the neck. Same mapping
// V2's vision steering was floor-validated with (TURN_SIGN = -1):
// neck panned right of centre -> spin "left" in trot terms.
static const int           SEARCH_FACE_SIGN    = -1;
// Two-leg balance: lifts FR + BL, stands on the FL + BR diagonal.
//
// A body on a diagonal pair can only fall ACROSS that line: toward the
// FR corner or toward the BL corner. "tip" is the tilt measured across
// the line (+ = falling toward FR), from pitch/roll relative to the
// four-leg level reference, plus its gyro rate.
//
// 2026-12-12 (v3): it is a SLOW, earned lift, not a quick one. The legs
// only keep rising while the body is balanced and still; if it starts
// to lean they stop, and if the lean grows they come back down a bit.
// While that happens the standing feet keep hunting for the sweet spot
// (COM search below). Gains blend from the gentle standing set to the
// stiff two-leg set as the legs rise, so it starts delicate.
//
// The pieces:
//
//  0. EARNED LIFT. lift rises by 1/BAL_LIFT_RISE_S per second only when
//     |tip| < BAL_OK_DEG, |rate| < BAL_OK_DPS and no leg is dabbing.
//     Between OK and BAL_BAD_DEG it waits. Past BAD it lowers by
//     1/BAL_LIFT_DROP_S per second. Full lift = green; it then holds
//     BAL_HOLD_MAX_MS (time counted only while fully up and balanced).
//
//  1. DABS. Each lifted leg watches the predicted tip toward its own
//     corner (tip + lead x rate). Past BAL_DAB_START it starts coming
//     down, and by BAL_DAB_FULL it is fully down: that is a fast touch-
//     down (BAL_DAB_DOWN_MS) and the foot catches the body. It stays
//     down until the body is level and still again, then lifts slowly
//     (BAL_DAB_UP_MS). Fast down, slow up, plus a minimum hold: that
//     asymmetry is what keeps it from chattering.
//  2. COM SHIFT + SEARCH. The stance feet slide fore/aft. Moving the
//     body back moves its weight toward the BL side of the line, and
//     forward toward FR. A slow integral (BAL_SEARCH_KI) walks the feet
//     to the spot where the body stops leaning -- the sweet spot -- and
//     a small fast PD on top reacts to wobbles. Rate-limited so the feet
//     move smoothly.
//  3. Stiffer level PID (nano_demo.ino, BALANCE_KP/KD): more P for a
//     quick response, D on a low-passed gyro so it damps without
//     amplifying noise, and no I term (an integral makes a balancer
//     overshoot).
//
// Keep the 33 degree lift. Center the reach so the airborne legs
// can shift mass against the lean while retaining servo headroom.
static const float         BAL_LIFT_DEG        = 33.0f;   // upper motor lift (was 22)
static const float         BAL_REACH_DEG       = 10.0f;   // leave travel both ways
static const float         BAL_SWING_MAX       = 12.0f;
static const float         BAL_SWING_GAIN      = 4.0f;
static const float         BAL_SWING_RATE      = 70.0f;
static const float         BAL_SPREAD_MAX      = 4.0f;
static const float         BAL_SPREAD_STEP     = 1.0f;   // Uno rounds to whole degrees
static const unsigned long BAL_PREP_MS         = 1500;    // level up on four legs first
static const float         BAL_LIFT_RISE_S     = 10.0f;   // 0 -> full lift, if balanced all the way
static const float         BAL_LIFT_DROP_S     = 4.0f;    // full -> 0 when clearly off balance
static const float         BAL_OK_DEG          = 1.0f;    // balanced enough to keep lifting
static const float         BAL_OK_DPS          = 6.0f;    // and still enough
static const float         BAL_BAD_DEG         = 2.5f;    // leaning: start lowering
static const unsigned long BAL_NO_PROGRESS_MS = 12000; // retry if lift or best hold stalls
static const unsigned long BAL_HOLD_MAX_MS     = 10000;   // balanced at full lift this long = success
static const unsigned long BAL_CATCH_MS        = 100;     // abort: all legs down, fast
// BENCH: +1 if "+tip" really is falling toward FR. If a dab comes down
// on the wrong (rising) side, flip to -1.
static const int           BAL_TIP_SIGN        = +1;
static const float         BAL_DAB_LEAD_S      = 0.14f;   // predict 140 ms ahead (servo needs ~95 ms for 33 deg)
static const float         BAL_DAB_START_DEG   = 2.0f;    // leg starts coming down (lets the feet + PID try first)
static const float         BAL_DAB_FULL_DEG    = 4.5f;    // leg fully down (latched)
static const unsigned long BAL_DAB_DOWN_MS     = 60;      // full lift -> ground
static const unsigned long BAL_DAB_UP_MS       = 2600;    // ground -> full lift, only once settled (slow, earned)
static const unsigned long BAL_DAB_HOLD_MS     = 300;     // minimum time down (includes ~95 ms travel)
static const float         BAL_SETTLED_DEG     = 1.2f;    // re-lift once within this
static const float         BAL_SETTLED_DPS     = 7.0f;   // and this still
// COM shift (stance feet fore/aft). BENCH: if it makes it fall faster,
// flip BAL_SHIFT_SIGN; set BAL_SHIFT_KP = BAL_SHIFT_KD = 0 to disable.
static const int           BAL_SHIFT_SIGN      = +1;
static const float         BAL_SHIFT_KP        = 0.8f;    // deg of foot per deg of tip (fast part)
static const float         BAL_SHIFT_KD        = 0.04f;   // deg of foot per deg/s
static const float         BAL_SEARCH_KI       = 0.5f;    // sweet-spot search: deg of foot per deg*s
static const float         BAL_SEARCH_MAX_DEG  = 10.0f;
static const float         BAL_SHIFT_MAX_DEG   = 15.0f;
static const float         BAL_SHIFT_RATE_DPS  = 40.0f;   // initial stance setup
static const float         BAL_LOADED_RATE_DPS = 12.0f;   // limit rocking on the loaded diagonal
static const float         BAL_ABORT_DEG       = 20.0f;   // really falling over: stand
static const float         BAL_ABORT_RATE_DPS  = 300.0f;

// Play bow: front legs fold like the rear legs do in DOG_SIT (same
// deltas mirrored onto the front pair), rear stays standing. BENCH.
static const float PLAY_BOW_POSITION[8] = {125, 10, 55, 170, 145, 25, 35, 155};

// ========================== Engine state ===========================
enum LegSource : uint8_t { SRC_POSE, SRC_TROT };

static int           g_demoProgram    = 0;     // 8 or 9
static int           g_demoStep       = 0;
static bool          g_demoEnter      = true;
static unsigned long g_demoStepMs     = 0;     // step start time
static unsigned long g_demoLastMs     = 0;
static unsigned long g_demoMark       = 0;     // per-step scratch timestamp
static int           g_demoSub        = 0;     // per-step scratch counter
static uint32_t      g_demoCycleMark  = 0;
static float         g_demoYaw        = 0.0f;  // integrated gyro yaw (deg)
static float         g_gzBias         = 0.0f;
static float         g_gzBiasSum      = 0.0f;
static uint32_t      g_gzBiasN        = 0;
static bool          g_demoBalance    = false;
static bool          g_demoDone       = false; // action finished -> STANDING
static bool          g_neckOwned      = true;  // false = vision drives the neck
static unsigned long g_waveStartMs    = 0;     // paw shake overlay (0 = off)
static float         g_balLift        = 0.0f;  // 0..1 two-leg balance overlay
// g_balLift is the lower of the two commanded fractions. The other
// foot may lead slightly, but cannot skip a checkpoint or a support test.
static float balLead[2], balLeadFrom[2], g_balLiftFrom;
static const float BAL_MAX_LEAD = 0.06f;
static const float BAL_UNLOAD = 0.18f, BAL_LOW_HOLD = 0.40f;
static unsigned long balDwellMs;
static int balGate;
static float balFailureHeight, balRiskHeight;
static int balFailureSide, balRiskSide, balRiskCount;
static float         g_balP0          = 0.0f;  // level reference
static float         g_balR0          = 0.0f;
static float         g_dab[2]         = {0, 0}; // 0 = lifted, 1 = down. [0] FR, [1] BL
static bool          g_dabLatched[2]  = {false, false};
static unsigned long g_dabDownMs[2]   = {0, 0};
static float         g_balShift       = 0.0f;  // stance feet forward (deg)
static float         g_balShiftFrom   = 0.0f;
static float         g_balSearch      = 0.0f;  // learned sweet-spot foot offset
static unsigned long g_balHoldMs      = 0;     // time balanced at full lift
static bool          g_balGood        = false; // fully up, no dab, level and still
static bool          g_balActive      = false; // two-leg phase: stiffer PID
static float         g_searchYaw0     = 0.0f;
static unsigned long g_searchLostMs   = 0;
static int           g_searchTurns    = 0;

static LegSource     g_legSrc         = SRC_POSE;
static float         g_poseFrom[8];
static float         g_poseTo[8];
static unsigned long g_poseStartMs    = 0;
static unsigned long g_poseMs         = 1;
static float         g_lastLegs[8]    = {145, 25, 35, 155, 145, 25, 35, 155};

static float         g_ffPitch        = 0.0f;  // feed-forward body tilt
static float         g_ffRoll         = 0.0f;
static float         g_ffRearWiggle   = 0.0f;
static float         g_neckCmd        = 95.0f;
static float         g_neckTarget     = 95.0f;
static float         g_neckRate       = 120.0f;

// ============================ Helpers ==============================
static float demoClamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float demoSmooth(float t) { t = demoClamp(t, 0, 1); return t * t * (3 - 2 * t); }
static unsigned long stepAge(unsigned long now) { return now - g_demoStepMs; }

static void demoGoto(int step, unsigned long now) {
  g_demoStep   = step;
  g_demoEnter  = true;
  g_demoStepMs = now;
  g_demoMark   = 0;
  g_demoSub    = 0;
}

static bool enterStep() {
  const bool e = g_demoEnter;
  g_demoEnter = false;
  return e;
}

static void poseTo(const float target[8], unsigned long ms, unsigned long now) {
  for (int i = 0; i < 8; i++) {
    g_poseFrom[i] = g_lastLegs[i];
    g_poseTo[i]   = target[i];
  }
  g_poseStartMs = now;
  g_poseMs      = ms ? ms : 1;
  g_legSrc      = SRC_POSE;
}

static void neckTo(float offsetFromCenter, float rateDps) {
  g_neckTarget = demoClamp(DEMO_NECK_CENTER + offsetFromCenter, DEMO_NECK_MIN, DEMO_NECK_MAX);
  g_neckRate   = rateDps;
}

static bool neckArrived() {
  return fabsf(g_neckCmd - g_neckTarget) < 1.0f;
}

// forceTrot: spins always use the trot (quicker, proven) even when the
// crawl is the selected walking gait.
static void startTrot(float sideL, float sideR, bool forceTrot) {
  trotReset();
  trotForceKind(forceTrot ? 0 : -1);
  trotSetDrive(1.0f, sideL, sideR);
  g_legSrc = SRC_TROT;
  g_demoCycleMark = trotCyclesCompleted();
}

// Same mixing the IMU balance uses, driven open-loop: body tilt "pose".
static void applyTilt(float legs[8], float pitch, float roll) {
  for (int i = 0; i < 8; i++) {
    const float upBack = pitchSign[i] * pitchWeight[i] * pitch
                       + rollSign[i]  * rollWeight[i]  * roll;
    legs[i] += motorsUpBack[i] * upBack;
  }
}

// ======================== Public interface =========================
bool isDemoMode(int mode) {
  return mode >= 8 && mode <= 15;
}

// True once when an action has finished (the robot then stands).
bool demoTakeDone() {
  const bool d = g_demoDone;
  g_demoDone = false;
  return d;
}

// Differential stance trim changes FL/BR spacing independently of
// the common body shift. Only the IMU is available, no sole sensors.
static float balSwing, balSpread, balBest, balTrial, balDirection;
static float balCost, balBaseline, balElapsed, balFade;
static bool balTesting;
static int balMisses;
static float balCooldown;
static float balTipRate, balLineRate, balTrim;
// A catch can briefly make the measured tilt look perfect while the
// body is still bouncing. Wait for quiet on BOTH axes before unloading.
static const unsigned long BAL_RELEASE_QUIET_MS = 240;
static const unsigned long BAL_REPEAT_MS = 6000;
static unsigned long balReleaseSince, balCornerMs[2];
static int balRepeatCorner;
static bool passed70;
// One observation per high-load catch. Keep the learned gain across retries
// within this Balance command, but clear it when the floor may have changed.
struct CatchTuning {
  float gain[2]={.32f,.32f}, proven[2]={};
  int side=-1;
  unsigned long start=0, quietSince=0;
  bool blocked=false;
  void resetEvent() { side=-1; quietSince=0; blocked=false; }
  void observe(unsigned long now,float lift,float fr,float bl,bool quiet) {
    const bool clear=fr<.02f && bl<.02f;
    if(blocked) { if(clear) blocked=false; return; }
    if(side<0) {
      if(lift<.55f || (fr>.30f)==(bl>.30f)) return;
      side=fr>.30f?0:1;
      start=now; quietSince=0;
    }
    if((side==0?bl:fr)>.30f && now-start<=2000) {
      gain[side]=min(.62f,gain[side]+.10f);
      side=-1; blocked=true;
      return;
    }
    if(!quiet || !clear) quietSince=0;
    else if(!quietSince) quietSince=now;
    else if(now-quietSince>=500) {
      proven[side]=gain[side];
      side=-1;
      return;
    }
    if(now-start>5500) {
      if(proven[side]>0) gain[side]=proven[side];
      side=-1; blocked=true;
    }
  }
  float damping(float tip,float rate) const {
    if(tip*rate>=0) return 0;
    const int k=side>=0?side:(tip>0?0:1);
    return gain[k]*demoSmooth(fabsf(rate)/6.f)*demoSmooth((3.5f-fabsf(tip))/2.5f);
  }
};
static CatchTuning catchTuning;
#include "transfer.h"
static void resetStance() {
  balReleaseSince = balCornerMs[0] = balCornerMs[1] = 0;
  balRepeatCorner = -1;
  balLead[0] = balLead[1] = 0;
  balDwellMs = balGate = 0;
  passed70=false; catchTuning.resetEvent(); transfer.resetTrial();
  balFailureSide = 0;
  balFailureHeight = 0;
  balMisses = 0;
  balCooldown = 0;
  balSwing = balSpread = balBest = balTrial = balTrim = 0;
  balTipRate = balLineRate = balCost = balElapsed = 0;
  balTesting = false;
  balDirection = balFade = 1;
}

float demoAirFraction(int i) {
  if (i < 2 || i > 5) return 0;
  const int k = i < 4 ? 0 : 1;
  return (g_balLift + balLead[k]) * (1.0f - g_dab[k]);
}

// Capture the actual base pose, excluding PD offsets applied by the mixer.
void demoSeedPose(const float *base) {
  for (int i=0; i<8; ++i) g_lastLegs[i] = base[i];
}

static unsigned long balCatchMs, balQuietMs;
static bool balRetry;
enum { BF_NONE, BF_UNAVAILABLE, BF_STALE, BF_INVALID, BF_TILT, BF_RATE, BF_LOOP };
static int faultCode;
static unsigned long faultAge, healthySince, healthySample;
static bool recoverTiming, timingRetried, driftReset;

static int motionFault(unsigned long now,float p,float r,float x,float y) {
  if(!isfinite(p)||!isfinite(r)||!isfinite(x)||!isfinite(y)) return BF_INVALID;
  if(!balImuReady) return BF_UNAVAILABLE;
  if(fabsf(p)>BAL_ABORT_DEG || fabsf(r)>BAL_ABORT_DEG) return BF_TILT;
  if(fabsf(x)>BAL_ABORT_RATE_DPS || fabsf(y)>BAL_ABORT_RATE_DPS) return BF_RATE;
  if(now-balImuMs>120) return BF_STALE;
  if(balLoopStall) return BF_LOOP;
  return BF_NONE;
}
static float balCatchMark;
static unsigned long balStallMs;
static unsigned long balRetries;
// Session-only coordinate search. Compare the best quiet lift and longest
// continuous hold, using mean motion to break close ties. Never tune limits.
struct BalanceTrial {
  float shift, spacing, reach;
};
#include "balance_path.h"
static BalanceTrial balSeed, balChampion;
static float balTopScore, balPeak, balMotion, balBias, balDuration;
static unsigned long balProgressMs;
static unsigned int balProbe;

// A proven hold contains both the approach and the steady controller
// outputs. Do not replay individual motor frames or transient PD impulses.
struct BalanceMemory {
  uint32_t version, ms;
  BalanceTrial approach;
  float shift, spacing, trim, reach;
  uint32_t check;
};
static const char *BAL_KEY = "/kv/bal_hold";
static BalanceMemory balSaved = {}, balMean = {}, balRecall = {};
static bool balDirty = false, balWonTrial = false;
static unsigned long balLastWrite = 0;
static float balRecallMix = 0, balReachBias = 0;
static uint32_t holdChecksum() {
  const uint8_t *bytes = reinterpret_cast<const uint8_t*>(&balSaved);
  uint32_t hash = 2166136261u;
  for (size_t i=0; i<sizeof(balSaved)-sizeof(uint32_t); ++i)
    hash = (hash ^ bytes[i]) * 16777619u;
  return hash;
}

void loadBalanceMemory() {
  pathLearn.load();
  size_t n = 0;
  balDirty = false;
  if (kv_get(BAL_KEY, &balSaved, sizeof(balSaved), &n) != 0 ||
      n != sizeof(balSaved) || balSaved.version != 1 || balSaved.check != holdChecksum() ||
      !(balSaved.ms >= 2000 && balSaved.ms <= BAL_HOLD_MAX_MS &&
        fabsf(balSaved.approach.shift) <= 5 && fabsf(balSaved.approach.reach) <= 4 &&
        fabsf(balSaved.approach.spacing) <= BAL_SPREAD_MAX &&
        fabsf(balSaved.shift) <= BAL_SHIFT_MAX_DEG && fabsf(balSaved.spacing) <= BAL_SPREAD_MAX &&
        fabsf(balSaved.trim) <= 4 && balSaved.reach >= -6 && balSaved.reach <= 22))
    balSaved = {};
}

// Only called after all feet are down. Coalesce updates to limit flash wear.
void flushBalanceMemory(unsigned long now) {
  pathLearn.flush(now);
  if (!balDirty || (balLastWrite && now - balLastWrite < 30000)) return;
  balLastWrite = now;
  balSaved.check = holdChecksum();
  if (kv_set(BAL_KEY, &balSaved, sizeof(balSaved), 0) == 0) balDirty = false;
}

static float currentReach() {
  return demoClamp(BAL_REACH_DEG + (balSeed.reach + balSwing)
                  * demoSmooth((g_balLift - 0.10f) / 0.35f), -6.0f, 22.0f);
}

static float independentReach(int k) {
  const float delta = (k ? -pathLearn.differential : pathLearn.differential)
                    + (k ? pathLearn.biasBL : pathLearn.biasFR);
  return demoClamp(currentReach()+delta*demoSmooth((g_balLift-.18f)/.30f),-6,22);
}

static void rememberHold(unsigned long dtMs) {
  if (!g_balGood || !dtMs) return;
  const float w = float(dtMs) / float(g_balHoldMs);
  balMean.shift += w * (g_balShift - balMean.shift);
  balMean.spacing += w * (balSpread - balMean.spacing);
  balMean.trim += w * (balTrim - balMean.trim);
  balMean.reach += w * (currentReach() - balMean.reach);
  const uint32_t ms = min(g_balHoldMs, BAL_HOLD_MAX_MS);
  // A full success on a changed surface can replace a prior full
  // success. Do not rewrite flash for insignificant differences.
  const bool newSuccess = ms == BAL_HOLD_MAX_MS && ms == balSaved.ms &&
      (fabsf(balMean.shift-balSaved.shift) > 0.5f ||
       fabsf(balMean.spacing-balSaved.spacing) > 0.5f ||
       fabsf(balMean.reach-balSaved.reach) > 0.5f ||
       fabsf(balMean.trim-balSaved.trim) > 0.5f ||
       fabsf(balSeed.shift-balSaved.approach.shift) > 0.5f);
  if (ms < 2000 || (ms <= balSaved.ms && !newSuccess)) return;
  balSaved = balMean;
  balSaved.version = 1;
  balSaved.ms = ms;
  balSaved.approach = balSeed;
  balDirty = balWonTrial = true;
}

static void recallHold() {
  balRecall = balSaved;
  balSeed = balChampion = balSaved.approach;
  balProbe = 0;
}

// Test support under partial load, then again when the other diagonal
// should be clear. This measures compliance, not toe or heel pressure.
static const float SUPPORT_HEIGHT[2] = {0.32f, 0.78f};
static const float SUPPORT_PULSE_DEG = 1.0f;
static const float SUPPORT_PEAK_DEG = 1.35f;
static const float SUPPORT_RETURN_DEG = 0.55f;
static const float SUPPORT_RATE_DPS = 12.0f;
static int supportStage, supportSide, supportReject, supportTry[2];
static unsigned long supportStart, supportSample;
static int supportSamples, supportLate;
static float supportPulse, supportTip0, supportLine0;
static float supportPeak[2], supportResidual[2], supportRate[2];
static float supportOrigin[2];
static unsigned long supportQuiet;
static bool upperRetry;
static int provenTrim, provenGate;
static void rememberFooting(int gate,int angle) {
  // Keep the first setting that earned the highest completed checkpoint.
  if(gate>=1 && gate>provenGate) {
    provenGate=gate;
    provenTrim=angle;
  }
}


static void resetSupport() {
  upperRetry=false; supportQuiet=0;
  supportStage = supportReject = 0;
  supportSide = -1;
  supportPulse = 0;
  for (int k=0; k<2; ++k) supportPeak[k] = supportResidual[k] = supportRate[k] = 0;
}

static bool checkSupport(unsigned long now, bool ready, bool clear, float tip, float line) {
  if (supportStage >= 2 || g_balLift < SUPPORT_HEIGHT[supportStage]) return false;
  if (supportSide < 0) {
    if (!ready || !clear || balTesting) return true;
    supportSide = 0;
    supportStart = now;
  }
  const int k = supportSide;
  const unsigned long age = now - supportStart;
  supportPulse = 0;
  if (age < 180) {
    // Wait for a quiet baseline before EACH pulse. Do not push through a catch.
    if (!ready || !clear) { supportSide = -1; return true; }
    supportTip0 = tip;
    supportLine0 = line;
    supportPeak[k] = supportResidual[k] = supportRate[k] = 0;
    supportQuiet=0;
    supportSamples = supportLate = 0;
    supportSample = balImuMs;
    return true;
  }
  // Negative trim extends FL and shortens BR. Reverse to test BR.
  if (age < 480) {
    const float envelope = demoSmooth((age-180)/90.0f) * demoSmooth((480-age)/90.0f);
    supportPulse = (k ? 1 : -1) * SUPPORT_PULSE_DEG * envelope;
  }
  if (balImuMs != supportSample) {
    const bool gap=balImuMs-supportSample>45;
    supportSample = balImuMs;
    ++supportSamples;
    const float motion = hypotf(tip-supportTip0, line-supportLine0);
    supportPeak[k] = max(supportPeak[k], motion);
    supportRate[k] = max(supportRate[k], hypotf(balTipRate, balLineRate));
    if (age >= 680) {
      if(supportStage==1) {
        // At high load require a continuous quiet interval following the pulse.
        const bool quiet=ready && clear && motion<=SUPPORT_RETURN_DEG &&
                         hypotf(balTipRate,balLineRate)<=5;
        if(!quiet || gap) { supportQuiet=0; supportLate=0; }
        if(quiet) {
          if(!supportQuiet) supportQuiet=now;
          ++supportLate;
        }
        supportResidual[k]=motion;
      } else {
        ++supportLate;
        supportResidual[k] = max(supportResidual[k], motion);
      }
    }
  }
  const bool excessive = !clear || supportPeak[k] > SUPPORT_PEAK_DEG ||
                         supportRate[k] > SUPPORT_RATE_DPS;
  if(!excessive && supportStage==1 && age>=820 &&
     (!supportQuiet || now-supportQuiet<160 || supportLate<6 || !ready || now-supportSample>45)) {
    if(age<1380) return true;
    supportReject=k+1;
    return true;
  }
  if (excessive || (age >= 820 && (supportResidual[k] > SUPPORT_RETURN_DEG || !ready))) {
    supportPulse = 0;
    supportReject = k+1;
    return true;
  }
  if (age >= 820) {
    if (supportSamples < 8 || supportLate < 2) { supportSide = -1; return true; }
    if (k == 0) {
      supportSide = 1;
      supportStart = now;
    } else {
      // Catch a markedly weaker side even below the absolute cutoff.
      const int weak = supportPeak[0] > supportPeak[1] ? 0 : 1;
      if (supportPeak[weak] > 0.85f && supportPeak[weak] > 2.5f*supportPeak[1-weak]) {
        supportReject = weak+1;
        return true;
      }
      ++supportStage;
      supportSide = -1;
    }
  }
  return true;
}

// FL command = shift + spacing, BR = shift - spacing. Split the change
// equally to move just one foot on the next approach. Try both signs
// because the IMU cannot tell a lifted toe from a lifted heel.
static bool retryFootPlacement() {
  if (!supportReject) { supportTry[0] = supportTry[1] = 0; return false; }
  const int k = supportReject-1;
  const float side = k == 0 ? 1.0f : -1.0f;
  const float current = balSeed.shift + side*balSeed.spacing;
  if (!supportTry[k]) supportOrigin[k] = current;
  while (supportTry[k] < 4) {
    const int i = supportTry[k]++;
    const float target = supportOrigin[k] + (i%2 ? 1 : -1) * (1 + i/2);
    const float step = (target-current)*0.5f;
    if (fabsf(balSeed.shift+step)>5 ||
        fabsf(balSeed.spacing+side*step)>BAL_SPREAD_MAX) continue;
    balSeed.shift += step;
    balSeed.spacing += side*step;
    balRecall = {};
    ++balRetries;
    return true;
  }
  supportTry[0] = supportTry[1] = 0;
  return false; // let the broader search vary the approach
}

static void startTrial(unsigned long now) {
  pathLearn.begin();
  if (balRetries && !balRecall.ms) {
    // A failed approach must not pull the next search back onto the same edge.
    for (auto &p : pathLearn.guide) p={};
  }
  resetSupport();
  balMean = {};
  balWonTrial = false;
  balRecallMix = balReachBias = 0;
  balPeak = balMotion = balBias = balDuration = 0;
  balProgressMs = now;
  balBest = balTrial = balSeed.spacing; // tuneSpacing slews the actual feet
}

static void recordTrial(unsigned long now, unsigned long dtMs) {
  const float t = dtMs * 0.001f;
  const float dp = filteredPitch - g_balP0, dr = filteredRoll - g_balR0;
  const float tip = BAL_TIP_SIGN * 0.7071f * (dr - dp);
  balMotion += t * (fabsf(tip) + 0.7071f*fabsf(dr+dp)
                    + 0.05f*(fabsf(balTipRate)+fabsf(balLineRate)));
  balBias += t * (demoClamp(tip,-2,2) + 2*(g_dab[0]-g_dab[1]));
  balDuration += t;
  if (g_dab[0] > 0.02f || g_dab[1] > 0.02f || balTesting) return;
  // A disturbance we have already recovered from must not steer a
  // later retry. Keep the corner timestamps for repeated catches.
  if (g_balLift > balFailureHeight + 0.06f || g_balHoldMs >= 1000)
    balFailureSide = 0;
  const float progress = g_balLift + 0.0001f*g_balHoldMs;
  if (progress >= balPeak + 0.01f) {
    balPeak = progress;
    balProgressMs = now;
  }
}

// Use the onset of the catch, before lowering changes the height.
// One vote per failed attempt. Ignore support pulses and successful holds.
static bool retryAtRiskHeight() {
  if (!balFailureSide) return false;
  const bool same = balRiskSide == balFailureSide && fabsf(balFailureHeight-balRiskHeight)<0.10f;
  balRiskHeight = same ? 0.7f*balRiskHeight + 0.3f*balFailureHeight : balFailureHeight;
  balRiskSide = balFailureSide;
  balRiskCount = same ? min(4,balRiskCount+1) : 1;
  // Three directed attempts, then let the wider search try spacing and
  // reach. Do not let one repeated miss wind up the stance indefinitely.
  if (balRiskCount>3) return false;
  const float step = balRiskSide * BAL_SHIFT_SIGN;
  balSeed.shift = demoClamp(balSeed.shift + step, -5, 5);
  if (balRiskCount>=2)
    balSeed.reach = demoClamp(balSeed.reach - balRiskSide, -4, 4);
  balRecall = {};
  ++balRetries;
  return true;
}

static void learnRetry() {
  if (retryFootPlacement()) return;
  // Give a newly proven position an unchanged retry before exploring.
  if (balWonTrial) {
    recallHold();
    ++balRetries;
    return;
  }
  if (retryAtRiskHeight()) return;
  if (balRecall.ms) {
    balSeed = balChampion = {0,0,0};
    balRecall = {};
    balTopScore = -1;
    ++balRetries;
    return;
  }
  const float score = balPeak - 0.015f * min(5.0f, balMotion / max(0.01f, balDuration));
  if (score > balTopScore + 0.002f) {
    balTopScore = score;
    balChampion = balSeed;
    balChampion.spacing = balBest; // only accepted spacing trials
    balProbe = 0;
  }
  // Return to the best known settings before trying one small change.
  // Favor the side which repeatedly needed support, then test the other
  // direction and alternate spacing and airborne reach. Vary step sizes.
  const float direction = balRepeatCorner >= 0 ? (balRepeatCorner == 0 ? 1.0f : -1.0f)
                                                : (balBias < 0 ? -1.0f : 1.0f);
  const float scale = 1.0f + (balProbe / 6) % 3;
  balSeed = balChampion;
  switch (balProbe % 6) {
    case 0: case 1:
      balSeed.shift += (balProbe%2 ? -1 : 1)*direction*BAL_SHIFT_SIGN*scale;
      if (fabsf(balSeed.shift)>5) balSeed.shift = balChampion.shift-(balSeed.shift-balChampion.shift);
      break;
    case 2: case 3:
      balSeed.spacing += (balProbe%2 ? -1 : 1)*scale*BAL_SPREAD_STEP;
      if (fabsf(balSeed.spacing)>BAL_SPREAD_MAX)
        balSeed.spacing = balChampion.spacing-(balSeed.spacing-balChampion.spacing);
      balSeed.spacing = demoClamp(balSeed.spacing,-BAL_SPREAD_MAX,BAL_SPREAD_MAX);
      break;
    default:
      balSeed.reach += (balProbe%2 ? 1 : -1)*direction*scale;
      if (fabsf(balSeed.reach)>4) balSeed.reach = balChampion.reach-(balSeed.reach-balChampion.reach);
  }
  balProbe = (balProbe+1)%18;
  ++balRetries;
}

// FL leg calibration. Positive offset is positive FL lower-servo travel.
// Near standing, the mirrored Links5-6 CAD model predicts ~0.61 mm of
// height change per lower degree versus ~0.93 mm per upper degree.
static const float SOLE_HEIGHT_RATIO = 0.66f;
static const float SOLE_LIFT_DEG = 11.0f;
static const float SOLE_NEUTRAL = 0.30f;
static const int SOLE_RANGE = 6;
static float soleTrim, soleLift, soleLiftFrom, solePitch[2], soleBase, soleRoll;
static int soleTarget, soleLeg, soleDir, soleOrigin;
static int soleSignAt[2*SOLE_RANGE+1];
static bool soleMidpoint, solePassed;
static unsigned long soleSince, soleLastSample;
static unsigned long baselineStart, relevelQuiet;
static int lastBlockedTrim;
static bool centering;
static float soleSum;
static int soleN;
#include "landing.h"
struct SoleResponse {
  float peak, rate, effort, residual, bias;
  unsigned samples, tail, recoveryMs;
  bool unsettled;
  float quality() const {
    return peak + .045f*rate + .35f*effort + residual + .00045f*max(0.f,float(recoveryMs)-400.f);
  }
};
static SoleResponse soleTestData[2], solePrevious[2];
static bool soleConfirm;
static float solePitchPD0, soleRollPD0;
static float correctionEffort() {
  return hypotf(lastCorrectionPitch,lastCorrectionRoll);
}
// Keep each pair until the sweep ends. Learn only the opposite component
// of weight transfer, never subtract a common fore/aft lean.
struct SoleCandidate {
  SoleResponse leg[2];
  bool measured, eligible;
};
static SoleCandidate soleMap[2*SOLE_RANGE+1];
static bool soleRanked;
static float soleTransfer;
static uint16_t soleReasons, soleTimes;
static uint8_t soleDecision;
static void notePair(int decision) {
  // During BA_SOLE the idle gate/hold fields describe the last completed pair.
  soleTimes=decision==7 ? 0 : uint16_t(soleTestData[0].recoveryMs/10 + 256*(soleTestData[1].recoveryMs/10));
  soleDecision=uint8_t(128+decision*16+soleTarget+SOLE_RANGE);
}
static bool choosePlacement() {
  float values[2*SOLE_RANGE+1];
  int n=0;
  for(const auto &c:soleMap) if(c.measured) {
    float v=.5f*(c.leg[0].bias-c.leg[1].bias);
    int j=n++;
    while(j && values[j-1]>v) { values[j]=values[j-1]; --j; }
    values[j]=v;
  }
  if(n<3) return false;
  soleTransfer=demoClamp(values[n/2],-1.25f,1.25f);
  int best=-1; float score=1e6f;
  for(int i=0;i<=2*SOLE_RANGE;i++) {
    const auto &c=soleMap[i];
    if(!c.eligible) continue;
    const float a=c.leg[0].quality(), b=c.leg[1].quality();
    float error=max(fabsf(c.leg[0].bias-soleTransfer),fabsf(c.leg[1].bias+soleTransfer));
    if(error>.90f) continue;
    float cost=max(a,b)+.25f*(a+b)+1.5f*error+.035f*abs(i-SOLE_RANGE);
    if(cost<score) { best=i; score=cost; }
  }
  if(best<0) return false;
  soleTarget=best-SOLE_RANGE;
  for(int k=0;k<2;k++) solePrevious[k]=soleMap[best].leg[k];
  soleConfirm=soleRanked=true;
  soleMidpoint=false;
  return true;
}
static void soleStartSweep() {
  memset(soleMap,0,sizeof(soleMap));
  soleRanked=false;
  memset(soleSignAt,0,sizeof(soleSignAt));
  soleOrigin = soleTarget;
  soleDir = 0;
  soleConfirm = soleMidpoint = solePassed = false;
}

void demoStart(int program, unsigned long now) {
  solePitch[0] = solePitch[1] = 0;
  lastBlockedTrim=SOLE_RANGE+1; centering=false;
  typicalLanding[0]=typicalLanding[1]=550;
  soleTrim = soleLift = soleLiftFrom = 0;
  soleDecision=soleReasons=0;
  provenGate=provenTrim=0;
  faultCode=BF_NONE;
  timingRetried=recoverTiming=driftReset=false;
  catchTuning=CatchTuning{};
  transfer=TransferControl{};
  soleTarget = soleLeg = 0;
  if(program==15) {
    for(int i=3;i>=0;--i) {
      const LiftPoint &point=pathLearn.saved.point[i];
      if(point.valid() && point.duration>=gateTime[i+1]) {
        soleTarget=constrain(int(roundf(point.sole)),-SOLE_RANGE,SOLE_RANGE);
        break;
      }
    }
  }
  soleStartSweep();
  resetStance();
  resetSupport();
  supportTry[0] = supportTry[1] = 0;
  balRiskSide = balRiskCount = 0;
  balRiskHeight = 0;
  g_demoProgram = program;
  g_demoYaw     = 0.0f;
  g_gzBiasSum   = 0.0f;
  g_gzBiasN     = 0;
  g_demoBalance = program == 15;
  balCatchMs = balQuietMs = balStallMs = 0;
  balSeed = balChampion = {0,0,0};
  balRecall = {};
  balRecallMix = balReachBias = 0;
  if (program == 15 && balSaved.ms) recallHold();
  balTopScore = -1;
  balProbe = 0;
  balRetry = false;
  balRetries = 0;
  g_balHoldMs = 0;
  g_balSearch = 0;
  g_ffPitch = g_ffRoll = g_ffRearWiggle = 0.0f;
  g_demoDone    = false;
  g_neckOwned   = true;
  g_waveStartMs = 0;
  g_balLift     = 0.0f;
  g_balShift    = 0.0f;
  g_balActive   = false;
  g_dab[0] = g_dab[1] = 0.0f;
  g_dabLatched[0] = g_dabLatched[1] = false;
  g_neckCmd     = commandedNeckAngle;   // start from where the neck is
  neckTo(0, 120);
  trotReset();
  poseTo(STANDING_POSITION, 600, now);
  g_demoLastMs  = now;
  demoGoto(0, now);
  ledSet(SCENE_OFF);
}

bool demoWantsBalance() {
  return g_demoBalance;
}

// True while standing on two legs: nano_demo.ino uses the stiffer
// balance gains (BALANCE_KP/KD) instead of the standing ones.
bool demoTwoLegBalance() {
  return g_balActive;
}

// 0..1: how far the legs are up. The level PID blends from the gentle
// standing gains (0) to the stiff two-leg gains (1) with it.
float demoTwoLegBlend() {
  return g_balActive ? g_balLift : 0.0f;
}

int demoCurrentStep() {
  return g_demoStep;
}

// ========================= DEMO 1: SEEK ============================
enum SeekStep {
  SK_DELAY, SK_SCAN, SK_NOTICE, SK_LOCKED, SK_WALK, SK_STOP, SK_SIT,
  SK_FOUND, SK_STANDUP, SK_HOLD
};

static void seekTick(unsigned long now) {
  switch (g_demoStep) {
    case SK_DELAY:
      if (enterStep()) { ledSet(SCENE_OFF); neckTo(0, 120); }
      if (stepAge(now) >= DEMO_START_DELAY_MS) demoGoto(SK_SCAN, now);
      break;

    case SK_SCAN: {
      if (enterStep()) {
        ledSet(SCENE_RED_SCAN);
        g_demoSub = 0;            // waypoint index
        g_demoMark = 0;           // dwell start
        neckTo(-SCAN_HALF_RANGE, SCAN_RATE_DPS);
      }
      // Body leans gently with the head.
      g_ffRoll = SCAN_BODY_LEAN * (g_neckCmd - DEMO_NECK_CENTER) / SCAN_HALF_RANGE;
      if (neckArrived()) {
        if (g_demoMark == 0) g_demoMark = now;
        if (now - g_demoMark >= SCAN_DWELL_MS) {
          g_demoMark = 0;
          g_demoSub++;
          if (g_demoSub >= SCAN_SWEEPS * 2) {
            demoGoto(SK_NOTICE, now);
          } else {
            neckTo((g_demoSub % 2 == 0) ? -SCAN_HALF_RANGE : SCAN_HALF_RANGE, SCAN_RATE_DPS);
          }
        }
      }
      break;
    }

    case SK_NOTICE: {
      if (enterStep()) { neckTo(0, NOTICE_SNAP_DPS); }
      g_ffRoll = SCAN_BODY_LEAN * (g_neckCmd - DEMO_NECK_CENTER) / SCAN_HALF_RANGE;
      if (g_demoMark == 0) {
        if (neckArrived()) g_demoMark = now;   // head is now dead ahead
        break;
      }
      const unsigned long t = now - g_demoMark;
      if      (t < 250)  { neckTo(0, NOTICE_SNAP_DPS); }
      else if (t < 420)  { neckTo(DOUBLE_TAKE_DEG, 300); }
      else if (t < 650)  { neckTo(0, 300); }
      else if (t < 1250) {
        ledSet(SCENE_LOCK_FLICK);
        g_ffPitch = PERK_PITCH * sinf(PI * float(t - 650) / 600.0f);
      } else {
        g_ffPitch = 0;
        g_ffRoll  = 0;
        demoGoto(SK_LOCKED, now);
      }
      break;
    }

    case SK_LOCKED:
      if (enterStep()) { ledSet(SCENE_GREEN); neckTo(0, 200); }
      if (stepAge(now) >= LOCKED_PAUSE_MS) demoGoto(SK_WALK, now);
      break;

    case SK_WALK: {
      if (enterStep()) startTrot(1.0f, 1.0f, false);   // selected gait (trot or crawl)
      const uint32_t cycles = trotCyclesCompleted() - g_demoCycleMark;
      const uint32_t spc    = trotStepsPerCycle();
      if (cycles >= uint32_t((DEMO_WALK_STEPS + spc - 1) / spc)) demoGoto(SK_STOP, now);
      break;
    }

    case SK_STOP:
      if (enterStep()) trotSetDrive(0.0f, 1.0f, 1.0f);
      if (trotIsStill()) {
        if (g_demoMark == 0) g_demoMark = now;
        if (now - g_demoMark >= 350) demoGoto(SK_SIT, now);
      }
      break;

    case SK_SIT:
      if (enterStep()) poseTo(DOG_SIT_POSITION, SIT_BLEND_MS, now);
      if (stepAge(now) >= SIT_BLEND_MS + 150) demoGoto(SK_FOUND, now);
      break;

    case SK_FOUND: {
      if (enterStep()) ledSet(SCENE_BLUE_FLASH);
      const unsigned long t = stepAge(now);
      // Two happy head wags, then look straight ahead.
      if (t < 1400) neckTo(14.0f * sinf(2.0f * PI * float(t) / 700.0f), 400);
      else          neckTo(0, 150);
      if (t >= FOUND_HOLD_MS) demoGoto(DEMO_LOOP ? SK_STANDUP : SK_HOLD, now);
      break;
    }

    case SK_STANDUP:
      if (enterStep()) { ledSet(SCENE_OFF); poseTo(STANDING_POSITION, 800, now); }
      if (stepAge(now) >= 2000) demoGoto(SK_SCAN, now);
      break;

    case SK_HOLD:
    default:
      // Stay sitting and flashing blue until the mode changes.
      break;
  }
}

// ======================== DEMO 2: TRICKS ===========================
enum TrickStep {
  TK_DELAY, TK_HELLO, TK_BOW, TK_SPIN_R, TK_SPIN_R_STOP, TK_SPIN_L,
  TK_SPIN_L_STOP, TK_HULA, TK_LEVEL, TK_SIT_WAVE, TK_FINALE,
  TK_STANDUP, TK_HOLD
};

// Spin in place until |yaw| reaches the target (gyro-measured).
static void spinTick(unsigned long now, int dir, int nextStep) {
  if (enterStep()) {
    ledSet(SCENE_CYAN);
    g_demoYaw = 0.0f;
    startTrot(dir * SPIN_STRIDE, -dir * SPIN_STRIDE, true);
  }
  if (fabsf(g_demoYaw) >= (SPIN_TARGET_DEG - SPIN_STOP_LEAD_DEG)
      || stepAge(now) >= SPIN_TIMEOUT_MS) {
    trotSetDrive(0.0f, dir * SPIN_STRIDE, -dir * SPIN_STRIDE);
    demoGoto(nextStep, now);
  }
}

static void spinStopTick(unsigned long now, int nextStep) {
  if (enterStep()) ledSet(SCENE_WHITE);
  if (trotIsStill()) {
    if (g_demoMark == 0) g_demoMark = now;
    if (now - g_demoMark >= 500) demoGoto(nextStep, now);
  }
}

static void tricksTick(unsigned long now) {
  switch (g_demoStep) {
    case TK_DELAY:
      if (enterStep()) { ledSet(SCENE_OFF); neckTo(0, 120); }
      // Robot is still: learn the gyro Z bias for the yaw integrator.
      if (stepAge(now) > 800 && fabsf(gz) < 5.0f) { g_gzBiasSum += gz; g_gzBiasN++; }
      if (stepAge(now) >= DEMO_START_DELAY_MS) {
        if (g_gzBiasN > 20) g_gzBias = g_gzBiasSum / float(g_gzBiasN);
        demoGoto(TK_HELLO, now);
      }
      break;

    case TK_HELLO:
      if (enterStep()) { ledSet(SCENE_PURPLE); neckTo(-55, 220); g_demoSub = 0; }
      if (neckArrived()) {
        g_demoSub++;
        if      (g_demoSub == 1) neckTo(55, 220);
        else if (g_demoSub == 2) neckTo(-30, 220);
        else if (g_demoSub == 3) neckTo(0, 220);
        else demoGoto(TK_BOW, now);
      }
      break;

    case TK_BOW: {
      if (enterStep()) poseTo(PLAY_BOW_POSITION, 500, now);
      const unsigned long t = stepAge(now);
      if (t > 550 && t < 550 + BOW_WIGGLE_MS) {
        const float env = sinf(PI * float(t - 550) / float(BOW_WIGGLE_MS));
        g_ffRearWiggle = BOW_WIGGLE_DEG * env * sinf(2.0f * PI * 3.0f * float(t - 550) / 1000.0f);
        neckTo(10.0f * sinf(2.0f * PI * float(t - 550) / 800.0f), 300);
      } else {
        g_ffRearWiggle = 0;
      }
      if (t >= 550 + BOW_WIGGLE_MS && g_demoMark == 0) {
        g_demoMark = now;
        neckTo(0, 200);
        poseTo(STANDING_POSITION, 450, now);
      }
      if (g_demoMark != 0 && now - g_demoMark >= 700) demoGoto(TK_SPIN_R, now);
      break;
    }

    case TK_SPIN_R:      spinTick(now, +1, TK_SPIN_R_STOP); break;
    case TK_SPIN_R_STOP: spinStopTick(now, TK_SPIN_L);      break;
    case TK_SPIN_L:      spinTick(now, -1, TK_SPIN_L_STOP); break;
    case TK_SPIN_L_STOP: spinStopTick(now, TK_HULA);        break;

    case TK_HULA: {
      if (enterStep()) { ledSet(SCENE_RAINBOW); poseTo(STANDING_POSITION, 300, now); neckTo(0, 200); }
      const unsigned long total = HULA_PERIOD_MS * HULA_LAPS;
      const unsigned long t = stepAge(now);
      const float env = demoSmooth(float(t) / 500.0f) * demoSmooth(float(total - min(t, total)) / 500.0f);
      const float w = 2.0f * PI * float(t) / float(HULA_PERIOD_MS);
      g_ffPitch = HULA_AMPLITUDE * env * sinf(w);
      g_ffRoll  = HULA_AMPLITUDE * env * cosf(w);
      // Head counter-tilts a little for character.
      neckTo(-12.0f * env * cosf(w), 400);
      if (t >= total) { g_ffPitch = g_ffRoll = 0; demoGoto(TK_LEVEL, now); }
      break;
    }

    case TK_LEVEL:
      if (LEVEL_HOLD_MS == 0) { demoGoto(TK_SIT_WAVE, now); break; }
      if (enterStep()) { g_demoBalance = true; neckTo(0, 200); }
      ledSet((fabsf(filteredPitch) < LEVEL_OK_DEG && fabsf(filteredRoll) < LEVEL_OK_DEG)
             ? SCENE_GREEN : SCENE_RED);
      if (stepAge(now) >= LEVEL_HOLD_MS) { g_demoBalance = false; demoGoto(TK_SIT_WAVE, now); }
      break;

    case TK_SIT_WAVE: {
      if (enterStep()) {
        ledSet(SCENE_YELLOW);
        poseTo(DOG_SIT_POSITION, 600, now);
        g_waveStartMs = now + 800;   // paw shake once the sit has settled
      }
      const unsigned long t = stepAge(now);
      const unsigned long waveMs = (unsigned long)(1000.0f * WAVE_COUNT / WAVE_HZ);
      if (t > 800 + 300 + waveMs + 500) demoGoto(TK_FINALE, now);
      break;
    }

    case TK_FINALE: {
      if (enterStep()) ledSet(SCENE_BLUE_FLASH);
      const unsigned long t = stepAge(now);
      if (t < 1400) neckTo(14.0f * sinf(2.0f * PI * float(t) / 700.0f), 400);
      else          neckTo(0, 150);
      if (t >= 6000) demoGoto(TK_STANDUP, now);
      break;
    }

    case TK_STANDUP:
      if (enterStep()) poseTo(STANDING_POSITION, 800, now);
      if (stepAge(now) >= 1200) {
        ledSet(SCENE_OFF);
        demoGoto(DEMO_LOOP ? TK_HELLO : TK_HOLD, now);
      }
      break;

    case TK_HOLD:
    default:
      break;
  }
}

// ============================ ACTIONS ==============================
enum ActionStep {
  AC_CAL, AC_SPIN, AC_SPIN_STOP, AC_FINISH,
  AC_SIT,
  AC_SHAKE_SIT, AC_SHAKE_PAW, AC_SHAKE_STAND,
  QS_LOOK, QS_TURN, QS_TURN_STOP, QS_FACE, QS_FACE_STOP, QS_FOUND, QS_GIVE_UP,
  BA_PREP, BA_LIFT, BA_LOWER, BA_CATCH, BA_SOLE, BA_REPLANT, BA_RELEVEL
};

// Two-leg balance controller, run every loop during BA_LIFT.
// Returns false when the tilt is too big to save (caller aborts).
static unsigned long g_balLastMs = 0;
// Compare equal windows at fixed lift. Allow 300 ms for the one-degree
// move and servo settling. Reject disturbed trials and stop probing once
// quiet. Never deliberately rock the robot to measure foot contact.
static void tuneSpacing(float dt, float score, bool safe, float guide) {
  if (balCooldown > 0) balCooldown -= dt;
  if (!safe || balCooldown > 0) {
    if (balTesting) balDirection = -balDirection;
    balTesting = false;
    balTrial = balBest;
    balElapsed = balCost = 0;
  } else {
    balElapsed += dt;
    if (balElapsed > 0.30f) balCost += score * dt;
    if (balElapsed >= 0.90f) {
      const float mean = balCost / (balElapsed - 0.30f);
      balElapsed = balCost = 0;
      if (balTesting) {
        if (mean < 0.85f * balBaseline) {
          balBest = balTrial;
          balMisses = 0;
        } else {
          balDirection = -balDirection;
          if (++balMisses >= 2) {
            balCooldown = 12.0f;  // allow an uninterrupted hold at the best setting
            balMisses = 0;
          }
        }
        balTrial = balBest;
        balTesting = false;
      } else if (mean > 0.65f && BAL_SPREAD_STEP > 0) {
        balBaseline = mean;
        if (fabsf(balBest + balDirection * BAL_SPREAD_STEP) > BAL_SPREAD_MAX)
          balDirection = -balDirection;
        balTrial = demoClamp(balBest + balDirection * BAL_SPREAD_STEP, -BAL_SPREAD_MAX, BAL_SPREAD_MAX);
        balTesting = true;
      }
    }
  }
  balSpread += demoClamp(demoClamp(balTrial+guide,-BAL_SPREAD_MAX,BAL_SPREAD_MAX) - balSpread, -7*dt, 7*dt);
}

// Advance each corner only as its load permits. Positive predicted tip
// means FR is low: unload FR more slowly while BL can continue rising.
static void advanceLift(unsigned long now, float dt, bool quiet, bool lowering, float predicted) {
  // Intermediate dwell only. Keep the four persistent profile slots intact.
  const bool at70=balGate==3 && !passed70;
  const float gate=at70 ? .70f : gateHeight[balGate];
  const float limit=supportStage<2 ? min(gate,SUPPORT_HEIGHT[supportStage]) : gate;
  if (!quiet) { balDwellMs=0; pathLearn.mean={}; }
  // On a moderate loss of balance descend to the last verified checkpoint.
  // Emergency touchdown, repeated catches, timeouts and aborts still win.
  if (pathLearn.returning) {
    const int back=pathLearn.returning;
    const float floorHeight=gateHeight[back];
    const float drop=dt/BAL_LIFT_DROP_S;
    g_balLift=max(floorHeight,g_balLift-drop);
    for(int i=0;i<2;i++) balLead[i]=max(0.0f,balLead[i]-drop);
    balDwellMs=0;
    pathLearn.mean={};
    if(g_balLift<=floorHeight && quiet) {
      balGate=back;
      if(back<=2) passed70=false;
      pathLearn.returning=0;
      balProgressMs=now;
    }
    return;
  }
  if (lowering) {
    const float drop = dt / BAL_LIFT_DROP_S;
    g_balLift = max(0.0f,g_balLift-drop);
    for (int k=0;k<2;k++) balLead[k] = max(0.0f,balLead[k]-drop);
    while(balGate>0 && g_balLift<gateHeight[balGate-1]) --balGate;
    if(g_balLift<.70f) passed70=false;
    return;
  }
  if (!quiet) return;
  if (balGate<4 && g_balLift>=gate) {
    const unsigned long ms=(unsigned long)(dt*1000.0f+0.5f);
    balDwellMs+=ms;
    if(at70) {
      if(balDwellMs>=1800) {
        passed70=true;
        balDwellMs=0;
        balProgressMs=now;
      }
      return;
    }
    if(balGate) pathLearn.sample(ms,soleTrim,independentReach(0),independentReach(1),correctionEffort());
    const unsigned long required=(soleRanked && balGate==0)?1500UL:gateTime[balGate];
    if (balDwellMs>=required) {
      pathLearn.commit(balGate);
      rememberFooting(balGate,soleTarget);
      pathLearn.mean={};
      ++balGate;
      balDwellMs=0;
      balProgressMs=now;
    }
    return;
  }
  const bool nearRisk = balRiskCount && fabsf(g_balLift-balRiskHeight)<0.10f;
  const bool retryUpper=upperRetry && supportStage==1 && g_balLift>=.60f;
  const float pace=1.f-.55f*demoSmooth((g_balLift-.60f)/.20f);
  const float rise = pace * dt / BAL_LIFT_RISE_S * ((nearRisk || retryUpper || (soleRanked && !balGate)) ? 0.5f : 1.0f);
  float next[2];
  for (int k=0;k<2;k++) {
    const float toward = k==0 ? predicted : -predicted;
    const float scale = 1.0f - 0.8f*demoSmooth((toward-0.2f)/0.8f);
    next[k] = min(limit, g_balLift + balLead[k] + rise*scale);
  }
  g_balLift = min(next[0],next[1]);
  for (int k=0;k<2;k++) balLead[k] = min(BAL_MAX_LEAD,next[k]-g_balLift);
}

// Only borrow a nearby record with a compatible calibration. Apply bounded
// corrections through the existing slew limits, never replay raw servo frames.
static void guideLift(float dt, float &shift, float &spacing, float &trim) {
  float targetFR=0, targetBL=0;
  shift=spacing=trim=0;
  float weight=0;
  for(int i=0;i<4;i++) {
    const bool returning=pathLearn.returning==i+1;
    const LiftPoint &p=returning ? pathLearn.recent[i] : pathLearn.guide[i];
    if(!p.valid() || fabsf(soleTrim-p.sole)>1 || (pathLearn.returning && !returning)) continue;
    const float w=returning ? 1.0f : max(0.0f,1.0f-fabsf(g_balLift-gateHeight[i+1])/.20f);
    if(!w) continue;
    shift+=w*p.shift; spacing+=w*p.spacing; trim+=w*p.trim;
    targetFR+=w*(p.fr-currentReach()); targetBL+=w*(p.bl-currentReach());
    weight+=w;
  }
  if(weight>0) {
    const float gain=pathLearn.returning ? .8f : (balRetries ? .22f : .45f);
    const float preload=balSeed.shift*demoSmooth(g_balLift/.25f)
                       +balRecallMix*(balRecall.shift-balSeed.shift);
    shift=demoClamp(gain*(shift-weight*preload),-2,2);
    spacing=demoClamp(gain*(spacing-weight*balBest),-1,1);
    trim=demoClamp(gain*(trim-weight*(balRecallMix*balRecall.trim)),-1.5f,1.5f);
    targetFR=demoClamp(gain*targetFR,-3,3);
    targetBL=demoClamp(gain*targetBL,-3,3);
  }
  pathLearn.biasFR+=demoClamp(targetFR-pathLearn.biasFR,-8*dt,8*dt);
  pathLearn.biasBL+=demoClamp(targetBL-pathLearn.biasBL,-8*dt,8*dt);
}

static bool returnToCheckpoint() {
  if(pathLearn.returning || pathLearn.recoveries>=2) return false;
  for(int back=balGate-1;back>=1;--back) {
    if(!pathLearn.recent[back-1].valid() || g_balLift<=gateHeight[back]+.02f) continue;
    transfer.replay=false;
    pathLearn.returning=back;
    pathLearn.guide[back-1]=pathLearn.recent[back-1];
    ++pathLearn.recoveries;
    if(back<3) supportStage=1;
    return true;
  }
  return false;
}

static bool balanceControl(unsigned long now) {
  float dt = g_balLastMs ? float(now - g_balLastMs) / 1000.0f : 0.0f;
  g_balLastMs = now;
  if (dt > 0.1f) dt = 0.1f;

  // Tilt across the FL-BR support line (+ = toward FR) and its rate.
  // Same signs the level PD uses: a corner is "low" when the PD would
  // extend that leg (FR: roll - pitch > 0).
  const float dp  = filteredPitch - g_balP0;
  const float dr  = filteredRoll  - g_balR0;
  const float tip     = float(BAL_TIP_SIGN) * 0.7071f * (dr - dp);
  const float line = 0.7071f * (dr + dp);
  const float rawRate = float(BAL_TIP_SIGN) * 0.7071f * (gx - gy);
  const float lineRate = 0.7071f * (gx + gy);
  const float alpha = dt / (0.035f + dt);
  balTipRate += alpha * (rawRate - balTipRate);
  balLineRate += alpha * (lineRate - balLineRate);
  const float tipRate = balTipRate;
  const float pred    = tip + BAL_DAB_LEAD_S * tipRate;

  faultCode=motionFault(now,tip,line,rawRate,lineRate);
  if(faultCode) return false;

  // No catch is needed when both feet are already commanded down.
  if (g_balLift <= 0.001f) {
    g_dab[0] = g_dab[1] = 0;
    g_dabLatched[0] = g_dabLatched[1] = false;
  }
  const bool settled = fabsf(tip) < BAL_SETTLED_DEG && fabsf(tipRate) < BAL_SETTLED_DPS
                    && fabsf(line) < 1.5f && fabsf(balLineRate) < BAL_SETTLED_DPS;
  if (!settled || fabsf(pred) >= BAL_DAB_START_DEG) balReleaseSince = 0;
  else if (!balReleaseSince) balReleaseSince = now;
  const bool release = balReleaseSince && now - balReleaseSince >= BAL_RELEASE_QUIET_MS;
  for (int k = 0; g_balLift > 0.001f && k < 2; k++) {
    // k = 0: FR catches a fall toward +tip. k = 1: BL catches -tip.
    const float toward = (k == 0) ? pred : -pred;
    float want = demoClamp((toward - BAL_DAB_START_DEG) / (BAL_DAB_FULL_DEG - BAL_DAB_START_DEG), 0.0f, 1.0f);
    if (supportSide < 0 && want > 0.30f && g_dab[k] <= 0.30f && !g_dabLatched[k]) {
      if(!transfer.tracking || now-transfer.catchAt>=2000) {
        balFailureSide = k==0 ? 1 : -1;
        balFailureHeight = g_balLift + balLead[k];
        transfer.observeCatch(now);
      }
    }
    if (want >= 1.0f && !g_dabLatched[k]) {
      // Count distinct contacts, not repeated predictions while planted.
      if (g_dab[k] < 0.55f && supportSide < 0) {
        if (balCornerMs[k] && now - balCornerMs[k] <= BAL_REPEAT_MS)
          balRepeatCorner = k;
        balCornerMs[k] = now;
      }
      g_dabLatched[k] = true;
      g_dabDownMs[k]  = now;
    }
    if (g_dabLatched[k]) {
      // Let go once the body is level again, or as soon as it is leaning
      // AWAY from this foot (it is not holding anything up then).
      const bool awayNow = (k == 0 ? tip : -tip) < -0.5f;
      if ((release || awayNow) && now - g_dabDownMs[k] >= BAL_DAB_HOLD_MS) g_dabLatched[k] = false;
      else want = 1.0f;
    }
    // Fast down, slow up.
    const float d = want - g_dab[k];
    const float maxDown = dt * 1000.0f / float(BAL_DAB_DOWN_MS);
    // A released foot stays where it is until the body is settled, then
    // lifts slowly -- never faster than the robot has earned.
    const float maxUp   = release ? dt * 1000.0f / float(BAL_DAB_UP_MS) : 0.0f;
    g_dab[k] += demoClamp(d, -maxUp, maxDown);
  }

  const bool dabbing = g_dab[0] > 0.3f || g_dab[1] > 0.3f;

  // Earned lift: rise only while balanced, wait while leaning a little,
  // come back down while leaning a lot.
  const bool balanced = !dabbing && fabsf(tip) < BAL_OK_DEG && fabsf(tipRate) < BAL_OK_DPS;
  const bool level = balanced && fabsf(line) < 2.0f && fabsf(balLineRate) < 8.0f;
  const bool clear = g_dab[0] < 0.02f && g_dab[1] < 0.02f;
  // Blend the learned corrections in as load transfers. Apply only
  // the change in blend to the integrators so live feedback stays active.
  if (balRecall.ms) {
    const float mix = demoSmooth((g_balLift - 0.12f) / 0.75f);
    const float change = mix - balRecallMix;
    balRecallMix = mix;
    balTrim = demoClamp(balTrim + change * balRecall.trim, -4, 4);
    balBest = balTrial = balSeed.spacing + mix * (balRecall.spacing - balSeed.spacing);
    balReachBias = mix * (balRecall.reach - BAL_REACH_DEG - balSeed.reach);
  }
  // Back down on a persistent partial catch before the 1.8 s stall reset.
  const bool upperHold=balGate==3 && !passed70 && g_balLift>=.70f;
  const bool creeping=transfer.drifting(dt,tip,tipRate,
      upperHold && clear && !pathLearn.returning && !balTesting && supportSide<0);
  const bool predictedRisk=transfer.warningAt(dt,g_balLift,tip,tipRate,
      clear && !pathLearn.returning && supportSide<0 && !supportReject && !balTesting);
  const bool early=creeping || predictedRisk;
  // Once both local returns have been used, lower under control before
  // the slowly growing lean becomes a full catch.
  driftReset=upperHold && early && pathLearn.recoveries>=2 && clear;
  if(driftReset) {
    balFailureSide=tip>0?1:-1;
    balFailureHeight=g_balLift;
  }
  const bool shallow=!clear && balStallMs>=350;
  if(supportSide<0 && !supportReject && (early || shallow || dabbing || fabsf(tip)>BAL_BAD_DEG || fabsf(line)>4)
     && returnToCheckpoint()) {
      transfer.replay=pathLearn.returning==1 && fabsf(soleTrim-2)<=1 &&
                      fabsf(g_balLift-.60f)<=.06f && tip>0 && g_dab[1]<.02f;
      if(early) {
        balFailureSide=tip>0?1:-1;
        balFailureHeight=g_balLift;
      }
    }
  const bool checking = !pathLearn.returning && checkSupport(now, level, clear, tip, line);
  // A small catch invalidates the upper probe. Remove the pulse, regain
  // 60% and redo BOTH sides. Hard failures still require four feet.
  if(supportReject && supportStage==1 && !upperRetry && !clear && !dabbing &&
     supportPeak[supportReject-1]<=SUPPORT_PEAK_DEG &&
     supportRate[supportReject-1]<=SUPPORT_RATE_DPS && returnToCheckpoint()) {
    upperRetry=true;
    supportReject=0;
    supportSide=-1;
    supportPulse=0;
  }
  float guidedShift, guidedSpacing, guidedTrim;
  guideLift(dt,guidedShift,guidedSpacing,guidedTrim);
  balTrim=demoClamp(balTrim+guidedTrim-pathLearn.lastTrim,-4,4);
  pathLearn.lastTrim=guidedTrim;
  // Do not move the stance search during a measured response. A disturbance
  // cancels the trial immediately. Common shift stays live throughout.
  const bool safe = clear && g_balLift > 0.2f && fabsf(pred) < 1.8f
                 && fabsf(line) < 2.8f && fabsf(tipRate) < 9 && fabsf(balLineRate) < 10;
  tuneSpacing(dt, fabsf(tip) + 0.55f*fabsf(line) + 0.08f*(fabsf(tipRate)+fabsf(balLineRate)),
              safe && !pathLearn.returning && supportSide < 0 && !balRecall.ms && (balTesting || !level),guidedSpacing);

  // Positive line lean loads BR. Extend BR and shorten FL to level it.
  if (supportSide < 0 && clear && fabsf(balLineRate) < 8 && g_balLift > 0.08f)
    balTrim = demoClamp(balTrim + 0.6f * line * dt, -4.0f, 4.0f);

  // A quiet average is insufficient if the gyro predicts imminent lean.
  const bool waiting70=upperHold;
  const bool atGate = waiting70 || (balGate<4 && g_balLift>=gateHeight[balGate]);
  catchTuning.observe(now,g_balLift,g_dab[0],g_dab[1],settled && level && !balTesting);
  const float brake=demoSmooth((g_balLift-.35f)/.25f)*catchTuning.damping(tip,tipRate);
  const bool unloading = !checking && clear && level && !balTesting
                      && (!atGate || fabsf(pred)<BAL_OK_DEG)
                      && (!waiting70 || (fabsf(tipRate)<4 && fabsf(balLineRate)<4));
  advanceLift(now,dt, unloading, fabsf(tip)>BAL_BAD_DEG || fabsf(line)>4.0f, pred);

  // Do not integrate the impact or the rebound into the stance. A
  // grounded corner supplies only a weak directional hint while loaded.
  {
    float err = tip;
    if (!clear) {
      const float side = g_dab[0] - g_dab[1];
      err = side * tip > 0.0f ? side : 0.0f;
    }
    // Unwind a shift left over from the opposite side during a slow lean.
    if(upperHold && clear && !balTesting && fabsf(tip)>.45f &&
       fabsf(tipRate)<4 && g_balSearch*tip*BAL_SHIFT_SIGN<0)
      g_balSearch*=1.f-min(1.f,dt*.75f);
    const float ki = g_balLift > 0.15f ? BAL_SEARCH_KI : 0.25f * BAL_SEARCH_KI;
    if (supportSide < 0) g_balSearch += float(BAL_SHIFT_SIGN) * ki * err * (1.f-brake) * dt;
    g_balSearch = demoClamp(g_balSearch, -BAL_SEARCH_MAX_DEG, BAL_SEARCH_MAX_DEG);
  }
  // Fast part on top, scaled with lift so it starts gentle.
  const float fast = float(BAL_SHIFT_SIGN) * (BAL_SHIFT_KP * (1.f-brake) * tip + BAL_SHIFT_KD * tipRate)
                   * (g_balLift > 0.15f ? g_balLift : 0.15f);
  const float preload = balSeed.shift * demoSmooth(g_balLift / 0.25f)
                      + balRecallMix * (balRecall.shift - balSeed.shift);
  const float fastLimit = clear ? 2.0f : 0.75f;
  const float localShift=transfer.update(dt,g_balLift,tip,tipRate,
      clear && !checking && !balTesting && !pathLearn.returning,pathLearn.returning!=0);
  const float wantShift = demoClamp(preload + guidedShift + localShift + g_balSearch + demoClamp(fast,-fastLimit,fastLimit), -BAL_SHIFT_MAX_DEG, BAL_SHIFT_MAX_DEG);
  // Keep the tested soles near their working angle during a fast tip.
  // The airborne mass and emergency touchdown retain their full speed.
  const float step = (g_balLift >= 0.30f || !clear ? BAL_LOADED_RATE_DPS : BAL_SHIFT_RATE_DPS) * dt;
  g_balShift += demoClamp(wantShift - g_balShift, -step, step);

  // Moving the airborne mass backward counters a forward/right fall.
  // Ease into this after initial clearance. A catching leg retracts its
  // own reach with its lift fraction, independently of the opposite leg.
  // Ease the position term as the body returns. Keep rate feedback and
  // both touchdown commands independent of the learned gain.
  const float swing = demoClamp(balReachBias - BAL_SWING_GAIN * ((1.f-brake)*tip + 0.09f*tipRate)
                                - 0.5f * float(BAL_SHIFT_SIGN) * g_balSearch,
                                -BAL_SWING_MAX, BAL_SWING_MAX);
  // A deep BL catch in 114716 drove FR reach from 22 to nearly zero
  // during the rebound. Limit that reversal while leaving touchdown fast.
  const bool reversing=(g_dab[1]>.55f && (tipRate>2 || tip>0)) ||
                       (g_dab[0]>.55f && (tipRate< -2 || tip<0));
  const float swingStep=BAL_SWING_RATE*dt*(1.f-.45f*brake)*(reversing?.55f:1.f);
  balSwing += demoClamp(swing - balSwing, -swingStep, swingStep);

  // Redistribute the counterweight when one corner is catching. Include
  // pitch along the support line so the two reaches need not move together.
  // Let the free leg help on the way down. As the body comes back,
  // unwind that extra reach rather than driving it across the diagonal.
  const float caught=g_dab[0]-g_dab[1];
  const float assist=demoSmooth(caught*pred/1.5f)*(1.f-brake);
  const float split = demoClamp(-1.6f*(line+.06f*balLineRate)
                                 - .45f*assist*balSwing*caught,-4,4);
  pathLearn.differential+=demoClamp(split-pathLearn.differential,-22*dt,22*dt);

  // Truly balancing: fully up, feet clear, level and still.
  g_balGood = balGate==4 && !pathLearn.returning && supportStage == 2 && level && clear && !balTesting && g_balLift >= 0.999f;

  // Yellow = a leg is down catching it; green = balancing; purple = working on it.
  ledSet((g_dab[0] > 0.5f || g_dab[1] > 0.5f) ? SCENE_YELLOW
         : (supportSide >= 0 ? SCENE_CYAN : (g_balGood ? SCENE_GREEN : SCENE_PURPLE)));
  return true;
}

// Compact USB records are acquired on board even without a connected PC.
static int16_t balanceScaled(float v,float scale) {
  return isfinite(v) ? int16_t(roundf(demoClamp(v*scale,-32767,32767))) : -32768;
}
void recordBalanceFrame(uint32_t now, bool active, const float *legs) {
  if(!balanceLog.due(now,active)) return;
  BalanceSample r={};
  r.ms=now; r.attempt=uint16_t(balRetries+1);
  r.dwell=balDwellMs; r.hold=g_balHoldMs;
  r.pitch=balanceScaled(filteredPitch,100); r.roll=balanceScaled(filteredRoll,100);
  r.gx=balanceScaled(gx,10); r.gy=balanceScaled(gy,10);
  r.pitchPD=balanceScaled(lastCorrectionPitch,100); r.rollPD=balanceScaled(lastCorrectionRoll,100);
  r.shift=balanceScaled(g_balShift,100); r.spread=balanceScaled(balSpread,100);
  r.trim=balanceScaled(balTrim,100); r.sole=balanceScaled(soleTrim,100);
  r.reachFR=balanceScaled(independentReach(0),100);
  r.reachBL=balanceScaled(independentReach(1),100);
  r.state=active ? g_demoStep : 255;
  r.gate=balGate; r.support=supportStage; r.led=ledGet();
  r.fr=balanceScaled(demoAirFraction(2),100); r.bl=balanceScaled(demoAirFraction(4),100);
  r.dabFR=balanceScaled(g_dab[0],100); r.dabBL=balanceScaled(g_dab[1],100);
  r.flags=(g_balGood?1:0)|(pathLearn.returning?2:0)|(balRecall.ms?4:0)|
          (supportReject?8:0)|(soleLeg?16:0)|(soleConfirm?32:0)|
          (pathLearn.dirty || balDirty ? 64:0)|(solePassed?128:0);
  r.imuAge=uint8_t(min(255UL,(unsigned long)(now-balImuMs)));
  for(int i=0;i<8;i++) r.motors[i]=uint8_t(balanceScaled(legs[i],1));
  if((r.state==BA_SOLE || r.state==BA_REPLANT) && soleDecision) {
    r.gate=soleDecision; r.hold=soleReasons; r.dwell=soleTimes;
  }
  if(r.state==BA_RELEVEL) r.dwell=uint16_t(min(65535UL,stepAge(now)));
  if(r.state==BA_CATCH && faultCode) {
    r.gate=128+faultCode;
    r.dwell=uint16_t(min(65535UL,faultAge));
  }
  if(r.state==BA_LIFT && soleRanked) r.gate|=64;
  balanceLog.add(r);
}

#ifdef ARDUINO
void printBalanceState() {
  Serial.print(" FR_lift="); Serial.print(demoAirFraction(2));
  Serial.print(" BL_lift="); Serial.print(demoAirFraction(4));
  Serial.print(" returning="); Serial.print(pathLearn.returning);
  Serial.print(" gate="); Serial.print(balGate);
  Serial.print(" dwell_ms="); Serial.print(balDwellMs);
  Serial.print(" risk_height="); Serial.print(balRiskHeight);
  Serial.print(" risk_side="); Serial.print(balRiskSide);
  Serial.print(" risk_count="); Serial.print(balRiskCount);
  Serial.print(" sole_score_FR="); Serial.print(soleTestData[0].quality());
  Serial.print(" sole_score_BL="); Serial.print(soleTestData[1].quality());
  Serial.print(" sole_trim="); Serial.print(soleTrim);
  Serial.print(" sole_leg="); Serial.print(soleLeg);
  Serial.print(" sole_FR="); Serial.print(solePitch[0]);
  Serial.print(" sole_BL="); Serial.print(solePitch[1]);
  Serial.print(" sole_mid="); Serial.print(soleMidpoint);
  Serial.print(" support_stage="); Serial.print(supportStage);
  Serial.print(" probe="); Serial.print(supportSide);
  Serial.print(" rejected="); Serial.print(supportReject);
  for (int k=0; k<2; ++k) {
    Serial.print(k ? " BR=" : " FL=");
    Serial.print(supportPeak[k]); Serial.print('/');
    Serial.print(supportRate[k]); Serial.print('/');
    Serial.print(supportResidual[k]);
  }
  Serial.print(" best_hold_ms="); Serial.print(balSaved.ms);
  Serial.print(" recalling="); Serial.print(balRecall.ms > 0);
  Serial.print(" save_pending="); Serial.print(balDirty || pathLearn.dirty);
  Serial.print(" retries="); Serial.print(balRetries);
  Serial.print(" seed_shift="); Serial.print(balSeed.shift);
  Serial.print(" seed_spacing="); Serial.print(balSeed.spacing);
  Serial.print(" seed_reach="); Serial.print(balSeed.reach);
  Serial.print(" best_score="); Serial.print(balTopScore);
  Serial.print(" repeat_corner="); Serial.print(balRepeatCorner);
  Serial.print(" catch_ms="); Serial.print(balCatchMs);
  Serial.print(" pitch="); Serial.print(filteredPitch);
  Serial.print(" roll="); Serial.print(filteredRoll);
  Serial.print(" lift="); Serial.print(g_balLift);
  Serial.print(" swing="); Serial.print(balSwing);
  Serial.print(" shift="); Serial.print(g_balShift);
  Serial.print(" spread="); Serial.print(balSpread);
  Serial.print(" trim="); Serial.print(balTrim);
  Serial.print(" dabFR="); Serial.print(g_dab[0]);
  Serial.print(" dabBL="); Serial.print(g_dab[1]);
  Serial.print(" hold_ms="); Serial.print(g_balHoldMs);
}
#endif

static void balanceAbort(unsigned long now) {
  faultAge=now-balImuMs;
  healthySince=0; healthySample=balImuMs;
  recoverTiming=!timingRetried && (faultCode==BF_STALE || faultCode==BF_LOOP);
  balRetry=false;
  soleLiftFrom = soleLift;
  supportPulse = 0;
  for (int k=0;k<2;k++) balLeadFrom[k] = balLead[k];
  g_balLiftFrom = g_balLift;
  g_balShiftFrom = g_balShift;
  g_balActive   = false;
  demoGoto(BA_CATCH, now);
}

static bool balanceFault(unsigned long now) {
  faultCode=motionFault(now,filteredPitch,filteredRoll,gx,gy);
  return faultCode!=BF_NONE;
}

bool demoSoleTesting() {
  return g_demoProgram==15 && g_demoStep==BA_SOLE;
}

// Equal weighting cancels much of the normal fore/aft weight transfer
// from lifting opposite corners. Positive pitch means the rear is low.
// Never infer toe pressure from one pitch reading.
static void evaluateSoles() {
  const float bias=.5f*(solePitch[0]+solePitch[1]);
  bool repeatable=true, usable=true;
  soleReasons=0;
  for(int k=0;k<2;++k) {
    const SoleResponse &r=soleTestData[k];
    const bool enough=r.samples>=6 && r.tail>=3;
    const bool consistent=fabsf(r.bias-solePrevious[k].bias)<.40f &&
                          fabsf(r.quality()-solePrevious[k].quality())<.85f;
    repeatable &= consistent;
    const unsigned mask=(!enough?1:0)|(fabsf(r.bias)>=1.35f?2:0)|(r.peak>=2.2f?4:0)|
      (r.rate>=16?8:0)|(r.effort>=1.6f?16:0)|((r.unsettled || r.residual>=.8f)?32:0)|
      (r.quality()>=3.6f?64:0)|((soleConfirm && !consistent)?128:0);
    soleReasons |= uint16_t(mask<<(8*k));
    usable &= enough && !r.unsettled && fabsf(r.bias)<1.8f && r.peak<2.6f && r.rate<19 &&
              r.effort<2.1f && r.residual<.95f && r.quality()<4.65f;
  }
  const bool centered=fabsf(bias)<=(soleMidpoint?.50f:SOLE_NEUTRAL);
  const bool calm=(soleReasons&0x7f7f)==0;
  SoleCandidate &c=soleMap[soleTarget+SOLE_RANGE];
  if(soleRanked) {
    const bool matches=fabsf(solePitch[0]-soleTransfer)<=.90f &&
                       fabsf(solePitch[1]+soleTransfer)<=.90f;
    if(usable && repeatable && matches && fabsf(bias)<=.75f) {
      notePair(5); solePassed=true; return;
    }
    notePair(6);
    c.eligible=false;
    if(choosePlacement()) return;
    soleTarget=0; soleStartSweep(); return;
  }
  c.measured=usable;
  c.eligible=usable && fabsf(bias)<=.75f;
  for(int k=0;k<2;k++) c.leg[k]=soleTestData[k];
  if(calm && centered && (!soleConfirm || repeatable)) {
    if(soleConfirm) { notePair(4); solePassed=true; }
    else {
      notePair(3);
      for(int k=0;k<2;k++) solePrevious[k]=soleTestData[k];
      soleConfirm=true;
    }
    return;
  }
  if(soleConfirm && !repeatable) c.eligible=false;
  notePair(!usable ? 0 : (!centered ? 1 : 2));
  soleConfirm=false;
  const bool wasMidpoint=soleMidpoint;
  soleMidpoint=false;
  // A near-zero mean cannot establish a direction.
  // Never revisit an already measured midpoint.
  const int sign = bias>=0 ? 1 : -1;
  const bool reliable=fabsf(bias)>SOLE_NEUTRAL;
  soleSignAt[soleTarget+SOLE_RANGE] = reliable ? sign : 2;
  if (!soleDir) soleDir = sign;
  for (int d=2;!wasMidpoint && reliable && d<=2*SOLE_RANGE;d++) {
    for (int dir=-1;dir<=1;dir+=2) {
      const int other = soleTarget + dir*d;
      if (abs(other)>SOLE_RANGE || soleSignAt[other+SOLE_RANGE]!=-sign) continue;
      const int mid=(soleTarget+other)/2;
      if(soleSignAt[mid+SOLE_RANGE]) continue;
      soleTarget=mid;
      soleMidpoint = true;
      return;
    }
  }
  // Explore the predicted direction first, then the reverse. Include
  // both end points even when the previous solution was an odd degree.
  for (int pass=0;pass<2;pass++) {
    int dir = pass ? -soleDir : soleDir;
    for (int d=2;d<=2*SOLE_RANGE+2;d+=2) {
      int next = constrain(soleOrigin+dir*d,-SOLE_RANGE,SOLE_RANGE);
      if (!soleSignAt[next+SOLE_RANGE]) { soleTarget=next; return; }
    }
  }
  if(choosePlacement()) return;
  soleTarget=0;
  soleStartSweep();
}

static void soleWait() {
  soleSince=0;
  soleN=0;
  soleSum=0;
  soleLastSample=balImuMs;
}

// White baseline waits freeze the integral to keep the two probes comparable.
// If level cannot be established, abandon the pair before unfreezing it.
static void beginRelevel(unsigned long now) {
  centering=lastBlockedTrim==soleTarget;
  lastBlockedTrim=soleTarget;
  solePassed=soleConfirm=soleRanked=false;
  soleDecision=soleReasons=soleTimes=0;
  soleLeg=0;
  soleLift=0;
  relevelQuiet=0;
  soleWait();
  demoGoto(BA_RELEVEL,now);
}

static void relevelTick(unsigned long now) {
  if(enterStep()) ledSet(SCENE_WHITE);
  if(balanceFault(now)) { balanceAbort(now); return; }
  const bool fresh=balImuMs!=soleLastSample;
  if(!fresh) return;
  if(balImuMs-soleLastSample>45) relevelQuiet=0;
  soleLastSample=balImuMs;
  const bool still=hypotf(gx,gy)<6;
  if(stepAge(now)>=3500) centering=true;
  if(centering) {
    soleTarget=0;
    if(still) soleTrim+=demoClamp(-soleTrim,-.10f,.10f);
  }
  if(!still || fabsf(soleTarget-soleTrim)>.001f ||
     hypotf(filteredPitch,filteredRoll)>=1.5f) {
    relevelQuiet=0;
    return;
  }
  if(!relevelQuiet) relevelQuiet=now;
  if(now-relevelQuiet>=600) {
    // A changed four-foot reference invalidates both halves of a pair.
    demoGoto(BA_SOLE,now);
  }
}

static void soleTick(unsigned long now) {
  if (enterStep()) {
    soleDecision=soleReasons=0;
    soleStartSweep();
    baselineStart=now;
    soleLeg=0;
    soleLift=0;
    soleWait();
  }
  if (balanceFault(now)) { balanceAbort(now); return; }
  const bool fresh = balImuMs!=soleLastSample;
  if (fresh) soleLastSample=balImuMs;
  if (!soleSince || now-soleSince<350) {
    ledSet(SCENE_WHITE);
    // This clock survives each rejected baseline sample. Never interrupt
    // an airborne test or accept a looser reference just to make progress.
    if(now-baselineStart>=2200 && soleLift==0) {
      beginRelevel(now);
      return;
    }
    // Never turn the planted leg while either test leg is lifted.
    if (fresh && fabsf(gx)<7 && fabsf(gy)<7)
      soleTrim += demoClamp(soleTarget-soleTrim,-0.10f,0.10f);
    if (fabsf(soleTarget-soleTrim)>0.001f || fabsf(gx)>7 || fabsf(gy)>7 ||
        filteredPitch*filteredPitch+filteredRoll*filteredRoll>2.25f) {
      soleWait();
      return;
    }
    if (!soleSince) {
      soleSince=now;
      landing.reset();
      soleTestData[soleLeg]={};
    }
    if (fresh) {
      soleSum+=filteredPitch;
      ++soleN;
      soleBase=soleSum/soleN;
      soleRoll+= (filteredRoll-soleRoll)/soleN;
      solePitchPD0=lastCorrectionPitch; soleRollPD0=lastCorrectionRoll;
    }
    return;
  }
  const unsigned long age=now-soleSince-350;
  if (age<420 && soleN<6) { soleWait(); return; }
  if (solePassed) {
    g_balP0=soleBase;
    g_balR0=soleRoll;
    startTrial(now);
    demoGoto(BA_LIFT,now);
    return;
  }
  ledSet(SCENE_CYAN);
  if (fabsf(filteredPitch-soleBase)>4 || fabsf(filteredRoll-soleRoll)>4 ||
      fabsf(gx)>60 || fabsf(gy)>60) {
    // Excessive motion: set the test leg down, discard the disturbed pair.
    const unsigned reason=((fabsf(filteredPitch-soleBase)>4 || fabsf(filteredRoll-soleRoll)>4)?4:0) |
                          ((fabsf(gx)>60 || fabsf(gy)>60)?8:0);
    soleReasons=uint16_t(reason<<(8*soleLeg)); notePair(7);
    soleLiftFrom=soleLift;
    demoGoto(BA_REPLANT,now);
    return;
  }
  if(fresh && !solePassed) {
    SoleResponse &r=soleTestData[soleLeg];
    const float motion=hypotf(filteredPitch-soleBase,filteredRoll-soleRoll);
    r.peak=max(r.peak,motion);
    r.rate=max(r.rate,hypotf(gx,gy));
    if(age>=530 && age<800) {
      ++r.samples;
      r.effort+=(hypotf(lastCorrectionPitch-solePitchPD0,lastCorrectionRoll-soleRollPD0)-r.effort)/r.samples;
    }
  }
  if (age<420) {
    soleLift=demoSmooth(age/420.0f);
  } else if (age<800) {
    soleLift=1;
    if (age<530) { soleN=0; soleSum=0; }
    else if (fresh) { soleSum+=filteredPitch-soleBase; ++soleN; }
  } else if (age<1220) {
    soleLift=1-demoSmooth((age-800)/420.0f);
  } else {
    soleLift=0;
    if(!fresh || !landing.update(age-1220,filteredPitch-soleBase,filteredRoll-soleRoll,
                                 hypotf(gx,gy),typicalLanding[soleLeg])) return;
    SoleResponse &r=soleTestData[soleLeg];
    r.tail=landing.current.n+landing.previous.n;
    r.residual=landing.residual;
    r.recoveryMs=landing.elapsed;
    r.unsettled=!landing.settled;
    if (soleN<6) { soleReasons=uint16_t(1u<<(8*soleLeg)); notePair(0); soleLeg=0; }
    else {
      solePitch[soleLeg]=soleSum/soleN;
      soleTestData[soleLeg].bias=solePitch[soleLeg];
      if (++soleLeg==2) {
        evaluateSoles();
        soleLeg=0;
      }
    }
    baselineStart=now;
    soleWait();
  }
}

static void actionTick(unsigned long now) {
  const int prog = g_demoProgram;
  const bool locked = neckHaveConfirmedTrack(now);

  switch (g_demoStep) {
    case AC_CAL:
      if (enterStep()) {
        neckTo(0, 150);
        if (prog == 14) { g_neckOwned = false; ledSet(SCENE_RED_SCAN); }
        else if (prog == 15) ledSet(SCENE_WHITE);
        else ledSet(SCENE_CYAN);
      }
      if (prog == 13) { demoGoto(AC_SIT, now); break; }
      if (prog == 12) { demoGoto(AC_SHAKE_SIT, now); break; }
      // Robot is still: learn the gyro Z bias for the yaw integrator.
      if (stepAge(now) > 150 && fabsf(gz) < 5.0f) { g_gzBiasSum += gz; g_gzBiasN++; }
      if (stepAge(now) >= ACTION_CAL_MS) {
        if (g_gzBiasN > 10) g_gzBias = g_gzBiasSum / float(g_gzBiasN);
        g_demoYaw = 0.0f;
        if      (prog == 14) { g_searchTurns = 0; demoGoto(QS_LOOK, now); }
        else if (prog == 15) demoGoto(BA_PREP, now);
        else                 demoGoto(AC_SPIN, now);
      }
      break;

    // ---- 10 / 11: spin 360 ----
    case AC_SPIN:      spinTick(now, prog == 10 ? +1 : -1, AC_SPIN_STOP); break;
    case AC_SPIN_STOP: spinStopTick(now, AC_FINISH); break;

    case AC_FINISH:
      if (enterStep()) {
        g_demoBalance = false;
        g_balLift = 0.0f;
        g_balShift = 0.0f;
        g_balActive = false;
        g_dab[0] = g_dab[1] = 0.0f;
        g_balSearch = 0.0f;
        ledSet(SCENE_OFF);
        trotForceKind(-1);
        if (g_legSrc == SRC_TROT) { g_legSrc = SRC_POSE; poseTo(STANDING_POSITION, 1, now); }
        g_demoDone = true;            // nano_demo.ino switches to STANDING
      }
      break;

    // ---- 13: sit (holds) ----
    case AC_SIT:
      if (enterStep()) { ledSet(SCENE_YELLOW); neckTo(0, 150); poseTo(DOG_SIT_POSITION, SIT_BLEND_MS, now); }
      break;

    // ---- 12: shake ----
    case AC_SHAKE_SIT:
      if (enterStep()) { ledSet(SCENE_YELLOW); neckTo(0, 150); poseTo(DOG_SIT_POSITION, 600, now); }
      if (stepAge(now) >= 800) demoGoto(AC_SHAKE_PAW, now);
      break;

    case AC_SHAKE_PAW: {
      if (enterStep()) { g_waveStartMs = now; neckTo(-10, 120); }   // head tilts at the "hand"
      const unsigned long waveMs = (unsigned long)(1000.0f * WAVE_COUNT / WAVE_HZ);
      if (stepAge(now) >= 300 + waveMs + 300 + 400) demoGoto(AC_SHAKE_STAND, now);
      break;
    }

    case AC_SHAKE_STAND:
      if (enterStep()) { neckTo(0, 150); poseTo(STANDING_POSITION, 800, now); }
      if (stepAge(now) >= 1000) demoGoto(AC_FINISH, now);
      break;

    // ---- 14: quick search ----
    case QS_LOOK:
      // Stop, level the body with the IMU, and let the neck sweep.
      if (enterStep()) {
        ledSet(SCENE_RED_SCAN);
        trotForceKind(-1);
        g_legSrc = SRC_POSE;
        poseTo(STANDING_POSITION, 200, now);
        g_demoBalance = true;
      }
      if (locked) { g_demoBalance = false; demoGoto(QS_FACE, now); break; }
      if (stepAge(now) >= SEARCH_LOOK_MS) {
        g_demoBalance = false;
        demoGoto(g_searchTurns >= SEARCH_STEPS ? QS_GIVE_UP : QS_TURN, now);
      }
      break;

    case QS_TURN: {
      if (enterStep()) {
        g_searchYaw0 = g_demoYaw;
        g_searchTurns++;
        startTrot(SEARCH_STRIDE, -SEARCH_STRIDE, true);
      }
      if (locked || fabsf(g_demoYaw - g_searchYaw0) >= SEARCH_STEP_DEG - SEARCH_STOP_LEAD_DEG
          || stepAge(now) >= 4000) {
        trotSetDrive(0.0f, SEARCH_STRIDE, -SEARCH_STRIDE);
        demoGoto(QS_TURN_STOP, now);
      }
      break;
    }

    case QS_TURN_STOP:
      enterStep();
      if (trotIsStill()) demoGoto(locked ? QS_FACE : QS_LOOK, now);
      break;

    case QS_FACE: {
      // Turn the body until the neck (tracking the iPad) is centred.
      if (enterStep()) {
        ledSet(SCENE_LOCK_FLICK);
        trotReset();
        trotForceKind(0);
        g_legSrc = SRC_TROT;
        g_searchLostMs = 0;
      }
      const float err = commandedNeckAngle - DEMO_NECK_CENTER;
      bool stop = false;
      if (!locked) {
        if (g_searchLostMs == 0) g_searchLostMs = now;
        if (now - g_searchLostMs > 1500) stop = true;        // lost it: keep searching
      } else {
        g_searchLostMs = 0;
      }
      if (fabsf(err) <= SEARCH_FACE_TOL_DEG || stepAge(now) >= 6000) stop = true;
      if (stop) {
        trotSetDrive(0.0f, 0.0f, 0.0f);
        demoGoto(QS_FACE_STOP, now);
      } else {
        const float dir = float(SEARCH_FACE_SIGN) * (err > 0 ? 1.0f : -1.0f);
        const float k = SEARCH_FACE_STRIDE * demoClamp(fabsf(err) / 30.0f, 0.4f, 1.0f);
        trotSetDrive(1.0f, dir * k, -dir * k);
      }
      break;
    }

    case QS_FACE_STOP:
      enterStep();
      if (trotIsStill()) demoGoto(locked ? QS_FOUND : QS_LOOK, now);
      break;

    case QS_FOUND:
      if (enterStep()) { ledSet(SCENE_GREEN); trotForceKind(-1); g_legSrc = SRC_POSE; poseTo(STANDING_POSITION, 200, now); }
      if (stepAge(now) >= 1500) demoGoto(AC_FINISH, now);   // keeps watching it from STANDING
      break;

    case QS_GIVE_UP:
      if (enterStep()) { ledSet(SCENE_RED); g_neckOwned = true; neckTo(0, 120); }
      if (stepAge(now) >= 1500) demoGoto(AC_FINISH, now);
      break;

    // ---- 15: two-leg balance ----
    case BA_PREP:
      if (enterStep()) { ledSet(SCENE_WHITE); neckTo(0, 120); poseTo(STANDING_POSITION, 400, now); g_demoBalance = true; }
      // Never adopt a crooked or moving pose as the level reference.
      if (!balImuReady || now - balImuMs > 120 ||
          !(filteredPitch*filteredPitch + filteredRoll*filteredRoll < 2.25f &&
            fabsf(gx) < 8 && fabsf(gy) < 8)) {
        balQuietMs = 0;
      } else if (!balQuietMs) {
        balQuietMs = now;
        g_balP0 = filteredPitch;
        g_balR0 = filteredRoll;
      } else {
        g_balP0 += 0.05f * (filteredPitch - g_balP0);
        g_balR0 += 0.05f * (filteredRoll - g_balR0);
      }
      if (stepAge(now) > 120 && balanceFault(now)) {
        balanceAbort(now);
      } else if (stepAge(now) >= BAL_PREP_MS && balQuietMs && now - balQuietMs >= 500) {
        balCatchMs = 0;
        g_dab[0] = g_dab[1] = 0.0f;
        g_dabLatched[0] = g_dabLatched[1] = false;
        g_balShift  = 0.0f;
        g_balSearch = 0.0f;
        g_balLift   = 0.0f;
        g_balHoldMs = 0;
        g_balGood   = false;
        g_balLastMs = 0;
        demoGoto(BA_SOLE, now);
      }
      break;

    case BA_SOLE: soleTick(now); break;
    case BA_RELEVEL: relevelTick(now); break;
    case BA_REPLANT:
      if (balanceFault(now)) { balanceAbort(now); break; }
      ledSet(SCENE_YELLOW);
      soleLift=soleLiftFrom*(1-demoSmooth(stepAge(now)/160.0f));
      if (stepAge(now)>=700) demoGoto(BA_SOLE,now);
      break;

    case BA_LIFT: {
      // Lift, search and hold all happen here; balanceControl() moves
      // g_balLift up or down depending on how balanced it is.
      if (enterStep()) { g_balActive = true; g_demoMark = now; }
      unsigned long dtMs = now - g_demoMark;
      if (dtMs > 100) dtMs = 100;
      g_demoMark = now;
      if (!balanceControl(now)) { balanceAbort(now); break; }
      // A partial catch can also stall below the yellow LED threshold.
      // Never force the supporting leg back up to clear a stuck latch.
      const float catchDepth = max(g_dab[0], g_dab[1]);
      if (catchDepth > 0.02f) {
        if (!balCatchMs || catchDepth < balCatchMark - 0.10f) {
          balCatchMark = catchDepth;
          balStallMs = 0;
        }
        balCatchMark = max(balCatchMark, catchDepth);
        balCatchMs += dtMs;
        balStallMs += dtMs;
      } else balCatchMs = balStallMs = 0;
      // Finish the emergency touchdown before freezing it for BA_LOWER.
      const bool repeated = balRepeatCorner >= 0 && g_dab[balRepeatCorner] >= 0.98f;
      const bool stuck = repeated || balStallMs >= 1800 || balCatchMs >= 6000
                      || (balCatchMs && g_balLift <= 0.001f);
      if (g_balGood) g_balHoldMs += dtMs;
      else g_balHoldMs = 0;
      if(g_balGood) {
        pathLearn.sample(dtMs,soleTrim,independentReach(0),independentReach(1),correctionEffort());
        if(g_balHoldMs>=2000) pathLearn.commit(4);
        if(g_balHoldMs>=BAL_HOLD_MAX_MS) pathLearn.finish();
      } else if(balGate==4) pathLearn.mean={};
      rememberHold(dtMs);
      recordTrial(now, dtMs);
      if (g_balHoldMs >= BAL_HOLD_MAX_MS) {
        demoGoto(BA_LOWER, now);               // success: blue
      } else if (driftReset || supportReject || stuck || (now - balProgressMs >= BAL_NO_PROGRESS_MS && !g_balGood)) {
        supportPulse = 0;
        // Keep this attempt's reach unchanged until the feet are down.
        balRetry = true;
        ledSet(SCENE_WHITE);
        demoGoto(BA_LOWER, now);
      }
      break;
    }

    case BA_LOWER:
      // Do not carry a retry through a sensor failure or fall.
      if (balRetry && balanceFault(now)) {
        balRetry = false;
        balanceAbort(now);
        break;
      }
      // Done: everything back down together, then standing.
      // g_balActive stays on: the gains fade with the lift as the legs come down.
      if (enterStep()) {
        if (g_balHoldMs >= BAL_HOLD_MAX_MS) ledSet(SCENE_BLUE);
        for (int k=0;k<2;k++) balLeadFrom[k] = balLead[k];
        g_balLiftFrom = g_balLift; g_balShiftFrom = g_balShift;
      }
      {
        const float k = 1.0f - demoSmooth(float(stepAge(now)) / 800.0f);
        balFade = k;
        for (int j=0;j<2;j++) balLead[j] = balLeadFrom[j]*k;
        g_balLift  = g_balLiftFrom * k;
        g_balShift = g_balShiftFrom * k;
      }
      if (stepAge(now) >= 1000) {
        g_balShift = 0;
        g_balActive = false;
        if (balRetry) {
          balRetry = false;
          flushBalanceMemory(now);
          learnRetry();
          pathLearn.begin();
          soleConfirm=solePassed=false;
          lastBlockedTrim=SOLE_RANGE+1;
          resetStance();
          soleTrim=0;
          if(provenGate) soleTarget=provenTrim;
          resetSupport();
          g_balSearch = 0;
          g_dab[0] = g_dab[1] = 0;
          g_dabLatched[0] = g_dabLatched[1] = false;
          balQuietMs = 0;
          demoGoto(BA_PREP, now);
        } else demoGoto(AC_FINISH, now);
      }
      break;

    case BA_CATCH:
      // Too far gone: all legs straight down, fast, then settle.
      if (enterStep()) ledSet(SCENE_RED);
      {
        const float k = 1.0f - demoClamp(float(stepAge(now)) / float(BAL_CATCH_MS), 0.0f, 1.0f);
        for (int j=0;j<2;j++) balLead[j] = balLeadFrom[j]*k;
        g_balLift = g_balLiftFrom*k;
        soleLift=soleLiftFrom*k;
      }
      balFade = 1.0f - demoClamp(float(stepAge(now)) / 300.0f, 0.0f, 1.0f);
      g_balShift = g_balShiftFrom * balFade;
      // Only one automatic restart per Balance command, for a short
      // timing interruption followed by verified quiet four-foot support.
      if(recoverTiming) {
        const int fault=motionFault(now,filteredPitch,filteredRoll,gx,gy);
        if((fault && fault!=BF_STALE) || (fault && stepAge(now)>500))
          recoverTiming=false;
        const bool steady=!fault && now-balImuMs<=40 && stepAge(now)>=300 &&
          hypotf(filteredPitch,filteredRoll)<1.5f && hypotf(gx,gy)<6;
        if(!steady || balImuMs-healthySample>45) healthySince=0;
        if(healthySample!=balImuMs) {
          healthySample=balImuMs;
          if(steady && !healthySince) healthySince=now;
        }
      }
      if(stepAge(now)>=1200) {
        g_balShift=0;
        if(recoverTiming && healthySince && now-healthySince>=800) {
          timingRetried=true; recoverTiming=false;
          resetStance(); resetSupport(); pathLearn.begin();
          g_balSearch=soleTrim=soleLift=0; soleLeg=0;
          g_dab[0]=g_dab[1]=0; g_dabLatched[0]=g_dabLatched[1]=false;
          balQuietMs=balCatchMs=balStallMs=0;
          g_balHoldMs=0; g_balGood=false;
          ++balRetries;
          demoGoto(BA_PREP,now);
        } else if(!recoverTiming || stepAge(now)>=3000) demoGoto(AC_FINISH,now);
      }
      break;

    default:
      break;
  }
}

// =========================== Per-loop ==============================
void demoUpdate(unsigned long now, float legs[8]) {
  unsigned long dtMs = now - g_demoLastMs;
  g_demoLastMs = now;
  if (dtMs > 100) dtMs = 100;
  const float dt = float(dtMs) / 1000.0f;

  // Gyro yaw integration (gz is the last BMI270 reading, deg/s).
  g_demoYaw += float(SPIN_YAW_SIGN) * (gz - g_gzBias) * dt;

  if      (g_demoProgram == 8) seekTick(now);
  else if (g_demoProgram == 9) tricksTick(now);
  else                         actionTick(now);

  // ---- legs ----
  if (g_legSrc == SRC_TROT) {
    trotUpdate(now, 0);
    trotFrame(STANDING_POSITION, legs);
  } else {
    const float t = demoSmooth(float(now - g_poseStartMs) / float(g_poseMs));
    for (int i = 0; i < 8; i++) legs[i] = g_poseFrom[i] + (g_poseTo[i] - g_poseFrom[i]) * t;
  }

  // Paw shake overlay (Demo 2 sit, Shake action): FR leg = indices 2,3.
  const unsigned long waveMs = (unsigned long)(1000.0f * WAVE_COUNT / WAVE_HZ);
  if (g_waveStartMs != 0 && now >= g_waveStartMs && now - g_waveStartMs >= 300 + waveMs + 300) {
    g_waveStartMs = 0;
  }
  if (g_waveStartMs != 0 && now >= g_waveStartMs) {
    // t = 0 when the paw starts rising.
    const unsigned long t = now - g_waveStartMs;
    float lift;  // 0..1 envelope: raise 300 ms, wave, lower 300 ms
    if      (t < 300)          lift = demoSmooth(t / 300.0f);
    else if (t < 300 + waveMs) lift = 1.0f;
    else                       lift = 1.0f - demoSmooth((t - 300 - waveMs) / 300.0f);
    const float wave = (t >= 300 && t < 300 + waveMs)
                     ? sinf(2.0f * PI * WAVE_HZ * float(t - 300) / 1000.0f) : 0.0f;
    legs[2] -= WAVE_LIFT_DEG * lift;                 // FR upper: lift = decreasing
    legs[3] += (WAVE_AMP_DEG * wave + WAVE_REACH_DEG) * lift;  // FR lower: reach forward + wave
  }

  // Two-leg balance overlay: lift FR (upper lifts by decreasing) and
  // BL (upper lifts by increasing), minus any dab; stands on FL + BR.
  // COM shift slides the stance feet: lower forward sign FL -, BR +.
  // Lower forward sign: FR +, BL -. A dab brings the paw back under the
  // body as well as down, so it lands where it can push.
  if (g_balLift > 0.0f) {
    const float fr = demoAirFraction(2);
    const float bl = demoAirFraction(4);
    const float reachFR=independentReach(0), reachBL=independentReach(1);
    legs[2] -= BAL_LIFT_DEG  * fr;   // FR upper: lift = decreasing
    legs[3] += reachFR * fr;   // FR lower: forward = increasing
    legs[4] += BAL_LIFT_DEG  * bl;   // BL upper: lift = increasing
    legs[5] -= reachBL * bl;   // BL lower: forward = decreasing
  }
  if (g_balShift != 0.0f || g_balLift > 0.0f) {
    // Preserve the tested FL angle while still allowing small corrections.
    legs[1] -= demoClamp(g_balShift + balSpread*balFade,-2.0f,2.0f);
    legs[7] += g_balShift - balSpread * balFade;
    legs[0] += (balTrim + supportPulse) * balFade;
    legs[6] += (balTrim + supportPulse) * balFade;
  }

  if (g_demoProgram==15) {
    const float angle = soleTrim*balFade;
    legs[1] += angle;
    legs[0] += SOLE_HEIGHT_RATIO*angle;
    if (soleLeg==0) legs[2] -= SOLE_LIFT_DEG*soleLift;
    else legs[4] += SOLE_LIFT_DEG*soleLift;
  }

  // Feed-forward tilt + rear wiggle.
  if (g_ffPitch != 0.0f || g_ffRoll != 0.0f) applyTilt(legs, g_ffPitch, g_ffRoll);
  if (g_ffRearWiggle != 0.0f) {
    legs[4] += g_ffRearWiggle;   // BL upper
    legs[6] += g_ffRearWiggle;   // BR upper (mirrored servo -> opposite hip motion)
  }
  for (int i = 0; i < 8; i++) {
    legs[i] = demoClamp(legs[i], 0.0f, 180.0f);
    g_lastLegs[i] = legs[i];
  }

  // ---- neck (rate-limited slew toward target) ----
  // Quick search lets the vision neck (neck.ino) sweep and track.
  if (!g_neckOwned) {
    g_neckCmd = commandedNeckAngle;
    return;
  }
  const float maxStep = g_neckRate * dt;
  const float d = g_neckTarget - g_neckCmd;
  g_neckCmd += demoClamp(d, -maxStep, maxStep);
  commandedNeckAngle = g_neckCmd;
}
