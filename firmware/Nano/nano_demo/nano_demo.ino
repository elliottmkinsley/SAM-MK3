// S.A.M. MK3 | Arduino Nano 33 BLE Sense Rev2
//
// The Nano combines the vision stream, IMU and USB/BLE commands. The
// Uno receives eight leg angles and a neck target over Serial1.
//
// vision_link.ino receives Nicla observations. neck.ino and steering.ino
// turn target displacement into head and body movement. Auto Follow
// deliberately runs without the IMU balance correction.
//
// trot.ino generates the diagonal trot and four-beat crawl. demo.ino
// handles the scripted routines, target search and experimental balance.
// ble_link.ino and comms.ino handle the controller and motor links.

#include <Arduino_BMI270_BMM150.h>
#include <ArduinoBLE.h>
#include "demo_types.h"


#include <math.h>  // atan2f, sqrtf, isfinite

extern "C" int kv_set(const char *full_name_key, const void *buffer, size_t size, uint32_t create_flags);
extern "C" int kv_get(const char *full_name_key, void *buffer, size_t buffer_size, size_t *actual_size);


#include "balance_log.h"

// ================ Forward decls for cross-file globals =========
// The Arduino IDE concatenates all .ino files in a sketch into a
// single translation unit and auto-prototypes functions across files,
// but NOT variables. The globals below live in vision_link.ino /
// neck.ino but are read from main.ino, so we forward-declare them
// here. Definitions stay in their owning files.
extern float    commandedNeckAngle;     // neck.ino
extern uint8_t  g_vision_status;        // vision_link.ino
extern uint8_t  g_vision_cx_norm;       // vision_link.ino
extern uint8_t  g_vision_cy_norm;       // vision_link.ino
extern uint8_t  g_vision_size_norm;     // vision_link.ino
extern uint8_t  g_vision_tof_close;     // vision_link.ino
extern uint32_t g_vision_packet_ms;     // vision_link.ino
extern uint32_t g_vision_frame_count;   // vision_link.ino
extern uint32_t g_vision_byte_count;    // vision_link.ino


// ============================ Modes ============================

static const int HOME_MODE            = 0;
static const int STANDING_MODE        = 1;
static const int STRAIGHT_LOOP_MODE   = 2;
static const int RIGHT_LOOP_MODE      = 3;
static const int LEFT_LOOP_MODE       = 4;
static const int DESKTOP_BALANCE_MODE = 5;
// Tracking arms Auto Follow. Motion waits for a confirmed target.
static const int AUTO_FOLLOW_MODE     = 6;
// Demos-fork additions.
static const int FAST_TROT_MODE       = 7;   // procedural trot, drive via GUI
static const int DEMO_SEEK_MODE       = 8;   // demo 1: fake "see it, walk to it, sit"
static const int DEMO_TRICKS_MODE     = 9;   // demo 2: spins, bow, IMU tricks
// One-shot actions (iPad "Actions" panel). Run by demo.ino; when an
// action finishes the robot drops back to STANDING by itself (Sit
// holds until you pick something else).
static const int ACT_SPIN_CW_MODE     = 10;  // gyro-measured 360 clockwise
static const int ACT_SPIN_CCW_MODE    = 11;  // gyro-measured 360 counter-clockwise
static const int ACT_SHAKE_MODE       = 12;  // sit + offer a paw
static const int ACT_SIT_MODE         = 13;  // dog sit, holds
static const int ACT_SEARCH_MODE      = 14;  // quick search: turn, level, look for the iPad
static const int ACT_BALANCE_MODE     = 15;  // try to balance on two diagonal legs


// ===================== WHAT RUNS AT POWER-ON =====================
// Chosen in Walk Studio ("Power-on" box) and saved in the Nano's flash,
// so switching demos never needs a file edit or reflash. Values:
//   BOOT_STAND (1)       -> stand still, vision ignored (safe default)
//   AUTO_FOLLOW_MODE (6) -> real autonomy: see the iPad, walk to it
//   FAST_TROT_MODE (7)   -> trot forward
//   DEMO_SEEK_MODE (8)   -> demo 1
//   DEMO_TRICKS_MODE (9) -> demo 2
// Demos start DEMO_START_DELAY_MS (demo.ino, 3 s) after boot so you can
// press record. DEFAULT_BOOT_PROGRAM is only used until the GUI saves one.
static const uint8_t BOOT_STAND           = 1;
static const uint8_t DEFAULT_BOOT_PROGRAM = BOOT_STAND;
static uint8_t       g_bootProgram        = DEFAULT_BOOT_PROGRAM;
static const char     BOOT_KV_KEY[]   = "/kv/boot_prog";
static const uint32_t BOOT_KV_MAGIC   = 0x424F4F54UL;  // "BOOT"

// AUTO_FOLLOW (real vision mode) walks with the fast procedural trot
// instead of the saved 8-keyframe loop. Steering + slow-down near the
// target still apply. Set false to get the exact V2 behaviour back.
static const bool  USE_FAST_TROT_IN_AUTO_FOLLOW = true;
// How hard steering bends the trot: side stride = 1 +/- K * turn_gain.
// 1.0 = inner side stops completely at full turn (pivot).
static const float TROT_STEER_K = 0.8f;


// =================== Desktop USB 0xBC protocol =================
// Mirror of `Walking calibration GUI/nano_tune_client.py` constants.
// Unchanged in V2 so the calibration GUI's tuning workflow keeps
// working out of the box.

static const uint8_t DESKTOP_PACKET_MARKER   = 0xBC;
static const uint8_t DESKTOP_PING            = 0x01;
static const uint8_t DESKTOP_PONG            = 0x02;
static const uint8_t DESKTOP_SET_FRAME       = 0x10;
static const uint8_t DESKTOP_SET_PID         = 0x11;
static const uint8_t DESKTOP_SET_MODE        = 0x12;
static const uint8_t DESKTOP_STATUS_REQUEST  = 0x13;
static const uint8_t DESKTOP_STATUS_RESPONSE = 0x14;
static const uint8_t DESKTOP_SAVE_LOOP       = 0x20;
// Demos-fork packets (fast trot). The old GUI never sends these.
static const uint8_t DESKTOP_SET_TROT        = 0x30;  // u16 cycle, 4 floats, u8 save
static const uint8_t DESKTOP_GET_TROT        = 0x31;
static const uint8_t DESKTOP_TROT_RESPONSE   = 0x32;  // u16 cycle, 4 floats
static const uint8_t DESKTOP_SET_DRIVE       = 0x33;  // float speed, float turn
static const uint8_t DESKTOP_SET_BOOT        = 0x34;  // u8 program (saved to flash)
static const uint8_t DESKTOP_GET_BOOT        = 0x35;
static const uint8_t DESKTOP_BOOT_RESPONSE   = 0x36;  // u8 program, u8 ble_connected
static const uint8_t DESKTOP_SET_GAIT        = 0x37;  // u8 kind (0 trot, 1 crawl), u8 save
static const uint8_t DESKTOP_GET_GAIT        = 0x38;
static const uint8_t DESKTOP_GAIT_RESPONSE   = 0x39;  // u8 kind

// Which wire the packet being handled arrived on; replies go back there.
static const uint8_t TRANSPORT_USB = 0;
static const uint8_t TRANSPORT_BLE = 1;
static uint8_t       g_replyTransport = TRANSPORT_USB;
static const uint8_t DESKTOP_ACK             = 0x7E;

static const uint8_t ACK_OK         = 0;
static const uint8_t ACK_BAD_LENGTH = 1;
static const uint8_t ACK_BAD_VALUE  = 2;
static const uint8_t ACK_BAD_MODE   = 3;

static const float   PID_MIN                  = 0.0f;
static const float   PID_MAX                  = 5.0f;
static const uint8_t DESKTOP_MAX_PAYLOAD      = 224;
static const unsigned long DESKTOP_FRAME_TIMEOUT_MS = 750;


// =============== Saved-loop KV-store persistence ===============

static const uint32_t SAVED_LOOP_MAGIC   = 0x52424C50UL;  // "RBLP"
static const uint16_t SAVED_LOOP_VERSION = 1;
static const int      SAVED_LOOP_FRAMES  = 8;
static const char     SAVED_LOOP_KV_KEY[] = "/kv/robot_loop";


// ====================== Milestone gate =========================
// Milestone 1: IMU PD self-balance is OFF for AUTO_FOLLOW. Walks the
// calibrated gait + steering only.
// Milestone 2: flip to true. Re-enables IMU PD for AUTO_FOLLOW, gated
// to the same stance-phase gait indices the saved loop modes use.
// Single-line edit. See balanceEnabled decision below.
static const bool ENABLE_IMU_BALANCE_IN_AUTO_FOLLOW = false;


// ===== AUTO_FOLLOW spatial intelligence (added 2026-06-26) ======
// All three constants below are AUTO_FOLLOW-only. They consume
// g_vision_size_norm (the per-frame distance proxy added to the
// Nicla->Nano wire on the same date) and never touch the calibrated
// gait, neck PD, steering math, or balance loop.
//
// Personal bubble (Behavior 1):
//   When size_norm >= BUBBLE_HALT_SIZE we treat the iPad as "in our
//   personal space" and freeze leg motion (return STANDING_POSITION)
//   while the neck and steering math keep running. Engagement is
//   sticky -- we only release once size_norm drops below
//   (BUBBLE_HALT_SIZE - BUBBLE_HYSTERESIS) -- so the robot doesn't
//   chatter on the threshold when the iPad bobbles in and out at the
//   edge of the bubble. A size_norm of 0 (no candidate blob) does
//   NOT release the bubble: we'd rather stay frozen on a momentary
//   detection dropout than lurch forward.
//
// Empirical anchors, locked in over two floor-test rounds on
// 2026-06-26:
//   size_norm ~= 120 at ~1.5 ft (slowdown should START here)
//   size_norm ~= 200 at ~1.0 ft (robot should be FULLY STOPPED here)
// Linear extrapolation between those two user-verified points.
// If a future round needs precision, read `size=` on the Nano's
// 1 Hz USB debug print at the exact desired engagement distance and
// dial these in directly -- the constants ARE the calibration knob.
static const uint8_t BUBBLE_HALT_SIZE   = 200;
static const uint8_t BUBBLE_HYSTERESIS  = 20;

// Sustained-release time (added 2026-06-27 after the bubble was seen
// disengaging at very close range). The cause is non-monotonic
// distance scaling: once the iPad fills more than the camera's FOV
// it starts CLIPPING at the frame edges, and the detected pixel area
// (and therefore size_norm) DROPS below the release threshold even
// though the iPad is closer than ever. Without protection, a single
// low frame would unfreeze the robot.
//
// Rule: while the bubble is engaged, a release-threshold size_norm
// reading must persist for BUBBLE_RELEASE_SUSTAIN_MS before we
// actually release. Brief drops (vision noise, frame clipping) reset
// the timer. A real "iPad moved comfortably away" reading is steady
// and naturally clears the timer over ~1 s of walking apart.
//
// Stale link / status=0 does NOT progress the timer either -- the
// lost-target pivot recovery upstream handles that case by demoting
// to STANDING after LOST_GRACE_MS, which clears the bubble anyway.
static const unsigned long BUBBLE_RELEASE_SUSTAIN_MS = 800;

// Distance-aware speed lerp (Behavior 2):
//   savedLoopIntervalMs from the calibration GUI is the "full speed"
//   anchor. As the iPad gets bigger (closer), we linearly stretch the
//   gait interval out toward SPEED_CREEP_MS so the robot slows down
//   as it closes in. Below SPEED_FAR_SIZE we walk at the GUI's
//   calibrated speed; above SPEED_NEAR_SIZE we creep; in between we
//   lerp.
//
//   This only ever SLOWS the robot down -- the GUI's calibrated
//   interval is the hard upper bound on gait rate.
//
//   SPEED_NEAR_SIZE sits just below BUBBLE_HALT_SIZE so the lerp
//   reaches creep moments before the bubble freezes the legs --
//   handoff: fast (>1.5 ft) -> lerp slowing -> creep (~1.05 ft)
//   -> halt (~1 ft).
static const uint8_t       SPEED_FAR_SIZE   = 120;
static const uint8_t       SPEED_NEAR_SIZE  = 190;
static const unsigned long SPEED_CREEP_MS   = 250;

// Lost-target pivot recovery (Behavior 3):
//   When AUTO_FOLLOW loses its vision lock, instead of immediately
//   demoting to STANDING we hold AUTO_FOLLOW for LOST_GRACE_MS while
//   forcing turn_gain to a fraction of its last-known value via
//   setTurnGainOverride(). The robot keeps walking and pivoting in
//   the direction it last saw the iPad, which is exactly the right
//   direction to scan to reacquire on a brief detection blip.
//
//   If lock returns within the grace window: override clears, normal
//   neck-driven steering resumes, no demote.
//   If grace expires: demote to STANDING as before.
//
//   LOST_PIVOT_GAIN < 1.0 because we want to KEEP turning but not
//   commit fully to a direction we can no longer verify. 0.6 keeps a
//   noticeable pivot without overshooting if the iPad reappears
//   right ahead.
static const unsigned long LOST_GRACE_MS    = 1500;
static const float         LOST_PIVOT_GAIN  = 0.6f;


// ===================== Mode + IMU state ========================

// Default boot mode: STANDING. Vision auto-promotion in loop() pushes
// us to AUTO_FOLLOW when a lock is fresh, and back down when it's
// lost -- unless the user has manually overridden the mode from the
// desktop GUI, in which case manual control wins.
static int  currentMode        = STANDING_MODE;
static bool autoLockedByUser   = false;

// Sticky AUTO_FOLLOW personal-bubble engagement (see BUBBLE_HALT_SIZE
// above). True = freeze the legs at STANDING_POSITION but keep the
// neck PD and steering math running. Cleared on AUTO_FOLLOW entry +
// when sustained-low size_norm passes the hysteresis edge for at
// least BUBBLE_RELEASE_SUSTAIN_MS.
static bool          g_bubble_halt              = false;

// Sustained-low timer: when bubble is engaged and size_norm drops
// below the release threshold, this gets set to nowMs. Reset to 0
// the instant size_norm climbs back above the release threshold OR
// hits 0 (no info). Bubble releases only after this has been
// non-zero for >= BUBBLE_RELEASE_SUSTAIN_MS.
static unsigned long g_bubbleReleaseSinceMs     = 0;

// ToF close halt (added 2026-06-27). Set when Nicla sends tof_close=1
// on the 6-byte wire frame while vision-locked. Authoritative <=1 ft
// stop; unlike g_bubble_halt (size_norm) this stays true when the iPad
// fills the camera and pixel area drops. Cleared when Nicla drops the
// flag or we leave AUTO_FOLLOW / lose vision lock.
static bool          g_tof_halt                 = false;

// Lost-target pivot recovery (see LOST_GRACE_MS above). 0 = not
// currently in the recovery window (either locked, or already
// demoted). Non-zero = millis() at which the lock was lost; the
// turn_gain override is active during this window.
static unsigned long g_lostSinceMs  = 0;

static float filteredPitch       = 0, filteredRoll       = 0;
static float lastPitchError      = 0, lastRollError      = 0;
static float lastCorrectionPitch = 0, lastCorrectionRoll = 0;

static float previousPitch = 0, previousRoll = 0;

static unsigned long balImuMs = 0;
static bool balImuReady = false;
static bool balLoopStall = false;
static float gx = 0, gy = 0, gz = 0;
static float ax = 0, ay = 0, az = 0;

static const float effectiveness  = 0.95;
static const float balanceTarget  = 0;
static const float DEADBAND       = 0.1f;
static const float GALLOP_DEADBAND = 0.1f;
static const float MAX_OFFSET     = 65.0f;

// PD constants (live-tunable from the GUI; defaults match the GUI's
// Self Balance Nano).
static float Kp_pitch = 0.3f, Kd_pitch = 0.04f;
static float Kp_roll  = 0.3f, Kd_roll  = 0.04f;

// Firmer controller used only in autonomous STANDING_MODE. Walking and
// desktop-streamed balance retain the live-tunable gains above.
//
// Floor tests showed Kp=0.80/Kd=0.10 and Kp=0.65/Kd=0.18 both
// overshot. The larger D term made it worse, indicating that gyro noise
// plus servo latency was being amplified. Use moderate gains, a real
// settle zone, and a standing-only output limit to prevent large kicks.
// Standing response: stiffer P so a lean produces a real leg correction
// (0.45 -> 0.70 servo deg per deg of tilt), a light D for damping, and a
// small deadband so the body settles level instead of resting off-level.
// Standing is static, so the accelerometer is clean; we trust it more
// (lower gyro weight) to cut the lag of the complementary filter.
static const float STANDING_KP_PITCH   = 0.45f;
static const float STANDING_KD_PITCH   = 0.04f;
static const float STANDING_KP_ROLL    = 0.45f;
static const float STANDING_KD_ROLL    = 0.04f;
static const float STANDING_DEADBAND   = 0.05f;
static const float STANDING_MAX_OFFSET = 28.0f;
// Gyro weight in the complementary filter while standing. 0.95 (the
// walking value) gives a ~20-loop accel time constant; 0.90 halves it.
static const float STANDING_EFFECTIVENESS = 0.90f;

// Integral term, standing only. A proportional-only loop with servo dead
// zone rests a few degrees off level (error must exceed the servo's
// dead zone before it moves). Ki slowly removes that offset without the
// phase lag a higher Kp would add. Clamped so it cannot wind up.
// Set STANDING_KI = 0.0f to disable.
static const float STANDING_KI           = 0.20f;
static const float STANDING_INTEGRAL_MAX = 6.0f;
static float standingIntegralPitch = 0.0f;
static float standingIntegralRoll  = 0.0f;

// Two-leg balance (Actions > Balance, demo.ino). On two feet the body
// falls fast, so it needs a much stiffer response than standing:
// ~1.8x the standing P. The earlier floor overshoot came from D acting
// on raw gyro noise, so here D uses a low-passed gyro (BALANCE_GYRO_LPF
// = new-sample weight, ~25 ms smoothing at 100 Hz) and stays moderate.
// No I term: an integral winds up during a dab and then overshoots.
// BENCH: if it shakes or buzzes, lower KP first (0.80 -> 0.65); if it
// sways slowly back and forth, raise KD (0.06 -> 0.09).
static const float BALANCE_KP         = 0.80f;
static const float BALANCE_KD         = 0.06f;
static const float BALANCE_MAX_OFFSET = 20.0f;
static const float BALANCE_GYRO_LPF   = 0.40f;
static float balanceGxF = 0.0f, balanceGyF = 0.0f;

static float motorOffsets[8] = {0, 0, 0, 0, 0, 0, 0, 0};

// Sign + weight arrays: which way each servo moves under pitch/roll
// correction, and how strongly. Identical to the GUI's tables.
static const int pitchSign[8] = {
  +1, +1,  // FL upper, FL lower
  +1, +1,  // FR upper, FR lower
  -1, -1,  // BL upper, BL lower
  -1, -1   // BR upper, BR lower
};
static const int rollSign[8] = {
  +1, +1,  // FL
  -1, -1,  // FR
  +1, +1,  // BL
  -1, -1   // BR
};
static const int motorsUpBack[8] = {-1, -1, 1, 1, -1, -1, 1, 1};
static const float pitchWeight[8] = {1, 0.2, 1, 0.2, 1, 0.2, 1, 0.2};
static const float rollWeight[8]  = {1, 0.2, 1, 0.2, 1, 0.2, 1, 0.2};

static const float HOME_POSITION[8]     = {180,  0,  0, 180, 180,  0,  0, 180};
static const float STANDING_POSITION[8] = {145, 25, 35, 155, 145, 25, 35, 155};

// "Dog sit" arrival pose for AUTO_FOLLOW when Nicla ToF close-stop fires
// (blue LED flashing). Front legs stay extended like standing; rear haunches
// fold under with hocks tucked.
//
// The first pose raised the rear because the rear servo directions
// were inverted on this chassis. Corrected 2026-06-27:
// BL upper DOWN from stand, BL lower DOWN;
// BR upper UP, BR lower UP (mirror of the failed delta). If still off,
// nudge BL indices 4,5 and BR 6,7 in 5-10 deg steps on the bench.
// 2026-12-11: deeper sit on request -- rear deltas x1.4 (further down),
// front legs extended ~8-13 deg more (chest higher). BENCH: if the
// front legs fold instead of straighten, swap FL to {152, 12} and FR
// to {28, 168}. Previous: {145, 30, 35, 150, 125, 10, 55, 170}.
static const float DOG_SIT_POSITION[8]  = {138, 38,  42, 142, 117,  4,  63, 176};

// 0..1 blend from STANDING -> DOG_SIT while g_tof_halt is active.
static float       g_sitBlend           = 0.0f;
static const float SIT_BLEND_RAMP       = 0.07f;  // ~15 loop passes to full sit

// Desktop-streamed base frame. Used when currentMode ==
// DESKTOP_BALANCE_MODE.
static float         desktopBaseFrame[8]   = {145, 25, 35, 155, 145, 25, 35, 155};
static bool          desktopStreamActive   = false;
static unsigned long lastDesktopFrameMs    = 0;

// Stored calibration loops. The straight loop is a fallback when
// procedural walking is disabled. The other loops are for manual turns.
static float savedStraightFrames[SAVED_LOOP_FRAMES][8] = {
  {145, 25, 35, 155, 145, 25, 35, 155},
  {180, 25, 35, 155, 145, 25,  0, 155},
  {180,  0, 35, 155, 145, 25,  0, 180},
  {145,  0, 35, 155, 145, 25, 35, 180},
  {145, 25, 35, 155, 145, 25, 35, 155},
  {145, 25,  0, 155, 180, 25, 35, 155},
  {145, 25,  0, 180, 180,  0, 35, 155},
  {145, 25, 35, 180, 145,  0, 35, 155}
};
static float savedRightFrames[SAVED_LOOP_FRAMES][8] = {
  {145, 25, 35, 155, 145, 25, 35, 155},
  {180, 25, 35, 155, 145, 25,  0, 155},
  {180,  0, 35, 155, 145, 25,  0, 180},
  {145,  0, 35, 155, 145, 25, 35, 180},
  {145, 25, 35, 155, 145, 25, 35, 155},
  {145, 25,  0, 155, 180, 25, 35, 155},
  {145, 25,  0, 180, 180,  0, 35, 155},
  {145, 25, 35, 180, 145,  0, 35, 155}
};
static float savedLeftFrames[SAVED_LOOP_FRAMES][8] = {
  {145, 25, 35, 155, 145, 25, 35, 155},
  {180, 25, 35, 155, 145, 25,  0, 155},
  {180,  0, 35, 155, 145, 25,  0, 180},
  {145,  0, 35, 155, 145, 25, 35, 180},
  {145, 25, 35, 155, 145, 25, 35, 155},
  {145, 25,  0, 155, 180, 25, 35, 155},
  {145, 25,  0, 180, 180,  0, 35, 155},
  {145, 25, 35, 180, 145,  0, 35, 155}
};
static unsigned long savedLoopIntervalMs    = 100;
static int           currentSavedLoopIndex  = 0;
static int           currentGaitIndex       = 0;
static float         interpolatedSavedLoopFrame[8] = {145, 25, 35, 155, 145, 25, 35, 155};
static unsigned long lastGaitTime           = 0;
static const unsigned long GALLOP_INTERVAL_MS = 100;

// AUTO_FOLLOW-only float-valued gait phase tracker. Owned separately
// from lastGaitTime because AUTO_FOLLOW's intervalMs varies with
// distance, and the modular-arithmetic phase calc used by
// STRAIGHT/RIGHT/LEFT (which assume a constant intervalMs) would
// jump multiple frames at a time every time the lerped interval
// changed. This tracker advances by dt/intervalMs each loop, so the
// phase is preserved across interval changes.
static float         g_autoFollowPhase      = 0.0f;
static unsigned long g_autoFollowLastTickMs = 0;

struct SavedLoopConfig {
  uint32_t magic;
  uint16_t version;
  uint16_t intervalMs;
  float kpPitch;
  float kdPitch;
  float kpRoll;
  float kdRoll;
  uint8_t straightFrames[SAVED_LOOP_FRAMES][8];
  uint8_t rightFrames[SAVED_LOOP_FRAMES][8];
  uint8_t leftFrames[SAVED_LOOP_FRAMES][8];
};

static unsigned long currentTime = 0;
static unsigned long previousTime = 0;


// ====================== Small helpers ==========================

static float clampRange(float value, float minValue, float maxValue) {
  if (value < minValue) return minValue;
  if (value > maxValue) return maxValue;
  return value;
}

static bool isValidMode(int mode) {
  return mode == HOME_MODE
      || mode == STANDING_MODE
      || mode == STRAIGHT_LOOP_MODE
      || mode == RIGHT_LOOP_MODE
      || mode == LEFT_LOOP_MODE
      || mode == DESKTOP_BALANCE_MODE
      || mode == AUTO_FOLLOW_MODE
      || mode == FAST_TROT_MODE
      || (mode >= DEMO_SEEK_MODE && mode <= ACT_BALANCE_MODE);
}

// FAST_TROT drive command (GUI sliders). speed -1..1, turn -1..1.
static float g_driveSpeed = 1.0f;
static float g_driveTurn  = 0.0f;

// Leaving a demo/action (e.g. Stop while sitting) eases back to the
// standing pose instead of snapping the legs straight.
static const unsigned long STAND_BLEND_MS = 700;
static float         g_standBlendFrom[8];
static unsigned long g_standBlendStartMs = 0;

// Single entry point for mode changes that need setup.
static float lastBasePose[8] = {145,25,35,155,145,25,35,155};
static void enterMode(int mode, unsigned long nowMs) {
  const int prev = currentMode;
  currentMode = mode;
  if (mode == STANDING_MODE && isDemoMode(prev)) {
    for (int i = 0; i < 8; i++) g_standBlendFrom[i] = interpolatedSavedLoopFrame[i];
    g_standBlendStartMs = nowMs ? nowMs : 1;
  }
  trotForceKind(-1);   // demos may have forced the trot for a spin
  if (mode == FAST_TROT_MODE && prev != FAST_TROT_MODE) {
    trotReset();
    g_driveSpeed = 1.0f;
    g_driveTurn  = 0.0f;
  }
  if (isDemoMode(mode)) {
    if (mode == ACT_BALANCE_MODE) demoSeedPose(lastBasePose);
    demoStart(mode, nowMs);   // (re)starts the script from the top
  }
  if (mode == AUTO_FOLLOW_MODE && prev != AUTO_FOLLOW_MODE) {
    trotReset();
  }
}

// "Is this mode driven by the saved 8-frame loop interpolator?"
// AUTO_FOLLOW uses the same interpolator as STRAIGHT_LOOP under the
// hood, then applies the live steering blend on top.
static bool isSavedLoopMode(int mode) {
  return mode == STRAIGHT_LOOP_MODE
      || mode == RIGHT_LOOP_MODE
      || mode == LEFT_LOOP_MODE
      || mode == AUTO_FOLLOW_MODE;
}

static float (*savedLoopForMode(int mode))[8] {
  switch (mode) {
    case RIGHT_LOOP_MODE:    return savedRightFrames;
    case LEFT_LOOP_MODE:     return savedLeftFrames;
    case STRAIGHT_LOOP_MODE:
    case AUTO_FOLLOW_MODE:
    default:                 return savedStraightFrames;
  }
}

static void resetSavedLoopToDefaults() {
  savedLoopIntervalMs = GALLOP_INTERVAL_MS;
  static const float DEFAULT_LOOP[SAVED_LOOP_FRAMES][8] = {
    {145, 25, 35, 155, 145, 25, 35, 155},
    {180, 25, 35, 155, 145, 25,  0, 155},
    {180,  0, 35, 155, 145, 25,  0, 180},
    {145,  0, 35, 155, 145, 25, 35, 180},
    {145, 25, 35, 155, 145, 25, 35, 155},
    {145, 25,  0, 155, 180, 25, 35, 155},
    {145, 25,  0, 180, 180,  0, 35, 155},
    {145, 25, 35, 180, 145,  0, 35, 155}
  };
  for (int i = 0; i < SAVED_LOOP_FRAMES; i++) {
    for (int j = 0; j < 8; j++) {
      savedStraightFrames[i][j] = DEFAULT_LOOP[i][j];
      savedRightFrames[i][j]    = DEFAULT_LOOP[i][j];
      savedLeftFrames[i][j]     = DEFAULT_LOOP[i][j];
    }
  }
}

static void applySavedLoopRuntime(
  float kpPitch,
  float kdPitch,
  float kpRoll,
  float kdRoll,
  uint16_t intervalMs,
  const uint8_t straightFrames[SAVED_LOOP_FRAMES][8],
  const uint8_t rightFrames[SAVED_LOOP_FRAMES][8],
  const uint8_t leftFrames[SAVED_LOOP_FRAMES][8]
) {
  Kp_pitch = clampRange(kpPitch, PID_MIN, PID_MAX);
  Kd_pitch = clampRange(kdPitch, PID_MIN, PID_MAX);
  Kp_roll  = clampRange(kpRoll,  PID_MIN, PID_MAX);
  Kd_roll  = clampRange(kdRoll,  PID_MIN, PID_MAX);
  savedLoopIntervalMs = max(20UL, min((unsigned long)intervalMs, 2000UL));
  for (int i = 0; i < SAVED_LOOP_FRAMES; i++) {
    for (int j = 0; j < 8; j++) {
      savedStraightFrames[i][j] = clampRange(float(straightFrames[i][j]), 0.0f, 180.0f);
      savedRightFrames[i][j]    = clampRange(float(rightFrames[i][j]),    0.0f, 180.0f);
      savedLeftFrames[i][j]     = clampRange(float(leftFrames[i][j]),     0.0f, 180.0f);
    }
  }
}

static void loadSavedLoopFromEeprom() {
  SavedLoopConfig cfg;
  size_t actualSize = 0;
  const int ret = kv_get(SAVED_LOOP_KV_KEY, &cfg, sizeof(cfg), &actualSize);
  if (ret != 0 || actualSize != sizeof(cfg) || cfg.magic != SAVED_LOOP_MAGIC || cfg.version != SAVED_LOOP_VERSION) {
    resetSavedLoopToDefaults();
    return;
  }
  applySavedLoopRuntime(cfg.kpPitch, cfg.kdPitch, cfg.kpRoll, cfg.kdRoll, cfg.intervalMs,
                        cfg.straightFrames, cfg.rightFrames, cfg.leftFrames);
}

static void persistSavedLoopToEeprom() {
  SavedLoopConfig cfg;
  cfg.magic      = SAVED_LOOP_MAGIC;
  cfg.version    = SAVED_LOOP_VERSION;
  cfg.intervalMs = uint16_t(max(20UL, min(savedLoopIntervalMs, 2000UL)));
  cfg.kpPitch    = Kp_pitch;
  cfg.kdPitch    = Kd_pitch;
  cfg.kpRoll     = Kp_roll;
  cfg.kdRoll     = Kd_roll;
  for (int i = 0; i < SAVED_LOOP_FRAMES; i++) {
    for (int j = 0; j < 8; j++) {
      cfg.straightFrames[i][j] = uint8_t(clampRange(savedStraightFrames[i][j], 0.0f, 180.0f));
      cfg.rightFrames[i][j]    = uint8_t(clampRange(savedRightFrames[i][j],    0.0f, 180.0f));
      cfg.leftFrames[i][j]     = uint8_t(clampRange(savedLeftFrames[i][j],     0.0f, 180.0f));
    }
  }
  kv_set(SAVED_LOOP_KV_KEY, &cfg, sizeof(cfg), 0);
}


// =============== Desktop 0xBC protocol handlers ================

static uint8_t desktopChecksum(uint8_t type, const uint8_t* payload, uint8_t payloadLen) {
  uint16_t sum = uint16_t(type) + uint16_t(payloadLen);
  for (uint8_t i = 0; i < payloadLen; i++) {
    sum += uint16_t(payload[i]);
  }
  return uint8_t(sum & 0xFF);
}

static void sendDesktopPacket(uint8_t type, const uint8_t* payload, uint8_t payloadLen) {
  uint8_t pkt[4 + DESKTOP_MAX_PAYLOAD];
  if (payloadLen > DESKTOP_MAX_PAYLOAD) return;
  pkt[0] = DESKTOP_PACKET_MARKER;
  pkt[1] = type;
  pkt[2] = payloadLen;
  if (payloadLen > 0 && payload != nullptr) memcpy(&pkt[3], payload, payloadLen);
  pkt[3 + payloadLen] = desktopChecksum(type, payload, payloadLen);
  const int total = 4 + payloadLen;

  if (g_replyTransport == TRANSPORT_BLE) {
    bleWrite(pkt, total);
    return;
  }
  // Guard USB CDC writes on the Nano 33 BLE. The mbed core's
  // USBSerial::write blocks for SECONDS per byte if no host is
  // draining the buffer. Without this guard, running on battery
  // (USB unplugged) hangs the loop.
  if (!Serial) return;
  Serial.write(pkt, total);
}

static void loadBootProgram() {
  struct { uint32_t magic; uint8_t program; } blob;
  size_t actual = 0;
  if (kv_get(BOOT_KV_KEY, &blob, sizeof(blob), &actual) == 0
      && actual == sizeof(blob) && blob.magic == BOOT_KV_MAGIC) {
    g_bootProgram = blob.program;
  }
}

static bool validBootProgram(uint8_t p) {
  return p == BOOT_STAND || p == AUTO_FOLLOW_MODE || p == FAST_TROT_MODE
      || p == DEMO_SEEK_MODE || p == DEMO_TRICKS_MODE;
}

static void saveBootProgram(uint8_t p) {
  struct { uint32_t magic; uint8_t program; } blob = { BOOT_KV_MAGIC, p };
  g_bootProgram = p;
  kv_set(BOOT_KV_KEY, &blob, sizeof(blob), 0);
}

static void sendDesktopAck(uint8_t packetType, uint8_t status) {
  uint8_t payload[2] = {packetType, status};
  sendDesktopPacket(DESKTOP_ACK, payload, 2);
}

static void sendDesktopStatus() {
  uint8_t payload[1 + 10 * sizeof(float) + 1 + sizeof(uint16_t) + sizeof(uint16_t)];
  const unsigned long nowMs = millis();
  unsigned long ageMs = DESKTOP_FRAME_TIMEOUT_MS;
  if (desktopStreamActive && lastDesktopFrameMs > 0) {
    ageMs = nowMs - lastDesktopFrameMs;
  }
  const uint16_t ageClamped     = uint16_t(min(ageMs, 65535UL));
  const uint16_t timeoutClamped = uint16_t(min(DESKTOP_FRAME_TIMEOUT_MS, 65535UL));
  payload[0] = uint8_t(currentMode & 0xFF);
  memcpy(&payload[1                              ], &Kp_pitch,            sizeof(float));
  memcpy(&payload[1 + 1 * sizeof(float)          ], &Kd_pitch,            sizeof(float));
  memcpy(&payload[1 + 2 * sizeof(float)          ], &Kp_roll,             sizeof(float));
  memcpy(&payload[1 + 3 * sizeof(float)          ], &Kd_roll,             sizeof(float));
  memcpy(&payload[1 + 4 * sizeof(float)          ], &filteredPitch,       sizeof(float));
  memcpy(&payload[1 + 5 * sizeof(float)          ], &filteredRoll,        sizeof(float));
  memcpy(&payload[1 + 6 * sizeof(float)          ], &lastPitchError,      sizeof(float));
  memcpy(&payload[1 + 7 * sizeof(float)          ], &lastRollError,       sizeof(float));
  memcpy(&payload[1 + 8 * sizeof(float)          ], &lastCorrectionPitch, sizeof(float));
  memcpy(&payload[1 + 9 * sizeof(float)          ], &lastCorrectionRoll,  sizeof(float));
  payload[1 + 10 * sizeof(float)] = desktopStreamActive ? 1 : 0;
  memcpy(&payload[1 + 10 * sizeof(float) + 1                       ], &ageClamped,     sizeof(uint16_t));
  memcpy(&payload[1 + 10 * sizeof(float) + 1 + sizeof(uint16_t)    ], &timeoutClamped, sizeof(uint16_t));
  sendDesktopPacket(DESKTOP_STATUS_RESPONSE, payload, sizeof(payload));
}

static void applyDesktopFrame(const uint8_t* payload) {
  for (int i = 0; i < 8; i++) {
    desktopBaseFrame[i] = clampRange(float(payload[i]), 0.0f, 180.0f);
  }
  desktopStreamActive = true;
  lastDesktopFrameMs  = millis();
}

static bool applyDesktopPid(const uint8_t* payload, uint8_t payloadLen) {
  if (payloadLen != 4 * sizeof(float)) return false;
  float values[4];
  memcpy(values, payload, sizeof(values));
  for (int i = 0; i < 4; i++) {
    if (!isfinite(values[i])) return false;
  }
  Kp_pitch = clampRange(values[0], PID_MIN, PID_MAX);
  Kd_pitch = clampRange(values[1], PID_MIN, PID_MAX);
  Kp_roll  = clampRange(values[2], PID_MIN, PID_MAX);
  Kd_roll  = clampRange(values[3], PID_MIN, PID_MAX);
  return true;
}

static bool saveLoopFromDesktop(const uint8_t* payload, uint8_t payloadLen) {
  const uint8_t expectedLen = uint8_t(sizeof(uint16_t) + (4 * sizeof(float)) + (3 * SAVED_LOOP_FRAMES * 8));
  if (payloadLen != expectedLen) return false;

  uint16_t intervalMs = 0;
  memcpy(&intervalMs, payload, sizeof(uint16_t));

  float values[4];
  memcpy(values, payload + sizeof(uint16_t), sizeof(values));
  for (int i = 0; i < 4; i++) {
    if (!isfinite(values[i])) return false;
  }

  const uint8_t* frameBytes = payload + sizeof(uint16_t) + sizeof(values);
  uint8_t straightFrames[SAVED_LOOP_FRAMES][8];
  uint8_t rightFrames[SAVED_LOOP_FRAMES][8];
  uint8_t leftFrames[SAVED_LOOP_FRAMES][8];
  for (int i = 0; i < SAVED_LOOP_FRAMES; i++) {
    for (int j = 0; j < 8; j++) {
      straightFrames[i][j] = uint8_t(constrain(int(frameBytes[(i * 8) + j]),                                     0, 180));
      rightFrames[i][j]    = uint8_t(constrain(int(frameBytes[(SAVED_LOOP_FRAMES * 8) + (i * 8) + j]),           0, 180));
      leftFrames[i][j]     = uint8_t(constrain(int(frameBytes[(2 * SAVED_LOOP_FRAMES * 8) + (i * 8) + j]),       0, 180));
    }
  }

  applySavedLoopRuntime(values[0], values[1], values[2], values[3], intervalMs,
                        straightFrames, rightFrames, leftFrames);
  persistSavedLoopToEeprom();
  return true;
}

static void handleDesktopPacket(uint8_t type, const uint8_t* payload, uint8_t payloadLen) {
  switch (type) {
    case 0x42: {
      if(g_replyTransport!=TRANSPORT_USB || payloadLen!=1) return;
      uint8_t out[224];
      const uint8_t n=balanceLog.summary(payload[0],out);
      sendDesktopPacket(0x43,out,n);
      return;
    }
    case 0x40: { // USB-only pull, never drives a mode change
      if (g_replyTransport!=TRANSPORT_USB || payloadLen!=4) return;
      uint32_t cursor;
      memcpy(&cursor,payload,4);
      uint8_t out[8+4*sizeof(BalanceSample)];
      const uint8_t n=balanceLog.read(cursor,out,millis());
      sendDesktopPacket(0x41,out,n);
      return;
    }
    case DESKTOP_PING:
      sendDesktopPacket(DESKTOP_PONG, nullptr, 0);
      return;

    case DESKTOP_SET_FRAME:
      if (payloadLen != 8) return;
      applyDesktopFrame(payload);
      // Streaming a frame implicitly drops us into DESKTOP_BALANCE
      // mode. This counts as a manual override; from now until
      // power-cycle, vision auto-promotion is disabled.
      currentMode      = DESKTOP_BALANCE_MODE;
      autoLockedByUser = true;
      return;

    case DESKTOP_SET_PID:
      if (!applyDesktopPid(payload, payloadLen)) {
        sendDesktopAck(type, ACK_BAD_VALUE);
        return;
      }
      sendDesktopAck(type, ACK_OK);
      return;

    case DESKTOP_SET_MODE:
      if (payloadLen != 1) {
        sendDesktopAck(type, ACK_BAD_LENGTH);
        return;
      }
      if (!isValidMode(int(payload[0]))) {
        sendDesktopAck(type, ACK_BAD_MODE);
        return;
      }
      if (int(payload[0]) == AUTO_FOLLOW_MODE) {
        // "Vision follow" button: stand and re-arm the real autonomy.
        // The vision auto-promote takes it into AUTO_FOLLOW on lock.
        enterMode(STANDING_MODE, millis());
        desktopStreamActive = false;
        autoLockedByUser    = false;
        sendDesktopAck(type, ACK_OK);
        return;
      }
      enterMode(int(payload[0]), millis());
      if (currentMode != DESKTOP_BALANCE_MODE) {
        desktopStreamActive = false;
      }
      // Any other explicit SET_MODE from the desktop is a manual
      // override: vision auto-promotion stays disabled until "Vision
      // follow" is pressed or the robot is power-cycled.
      autoLockedByUser = true;
      sendDesktopAck(type, ACK_OK);
      return;

    case DESKTOP_SET_BOOT:
      if (payloadLen != 1) { sendDesktopAck(type, ACK_BAD_LENGTH); return; }
      if (!validBootProgram(payload[0])) { sendDesktopAck(type, ACK_BAD_MODE); return; }
      saveBootProgram(payload[0]);
      sendDesktopAck(type, ACK_OK);
      return;

    case DESKTOP_SET_GAIT:
      if (payloadLen != 2) { sendDesktopAck(type, ACK_BAD_LENGTH); return; }
      if (payload[0] > 1) { sendDesktopAck(type, ACK_BAD_VALUE); return; }
      // Only while the legs are still and nothing scripted is running.
      if (payload[0] != trotGaitKind()
          && (isDemoMode(currentMode) || currentMode == AUTO_FOLLOW_MODE || !trotSetGaitKind(payload[0]))) {
        sendDesktopAck(type, ACK_BAD_MODE);
        return;
      }
      if (payload[1]) trotSaveToKv();
      sendDesktopAck(type, ACK_OK);
      return;

    case DESKTOP_GET_GAIT: {
      const uint8_t out[1] = { trotGaitKind() };
      sendDesktopPacket(DESKTOP_GAIT_RESPONSE, out, 1);
      return;
    }

    case DESKTOP_GET_BOOT: {
      const uint8_t out[2] = { g_bootProgram, bleState() };  // ble: 0 off/failed, 1 advertising, 2 connected
      sendDesktopPacket(DESKTOP_BOOT_RESPONSE, out, 2);
      return;
    }

    case DESKTOP_STATUS_REQUEST:
      sendDesktopStatus();
      return;

    case DESKTOP_SET_TROT: {
      if (payloadLen != sizeof(uint16_t) + 4 * sizeof(float) + 1) {
        sendDesktopAck(type, ACK_BAD_LENGTH);
        return;
      }
      TrotParams p;
      memcpy(&p.cycleMs, payload, sizeof(uint16_t));
      float v[4];
      memcpy(v, payload + sizeof(uint16_t), sizeof(v));
      for (int i = 0; i < 4; i++) {
        if (!isfinite(v[i])) { sendDesktopAck(type, ACK_BAD_VALUE); return; }
      }
      p.liftDeg = v[0]; p.fwdDeg = v[1]; p.backDeg = v[2]; p.duty = v[3];
      trotSetParams(p);
      if (payload[payloadLen - 1]) trotSaveToKv();
      sendDesktopAck(type, ACK_OK);
      return;
    }

    case DESKTOP_GET_TROT: {
      const TrotParams& p = trotGetParams();
      uint8_t out[sizeof(uint16_t) + 4 * sizeof(float)];
      const float v[4] = { p.liftDeg, p.fwdDeg, p.backDeg, p.duty };
      memcpy(out, &p.cycleMs, sizeof(uint16_t));
      memcpy(out + sizeof(uint16_t), v, sizeof(v));
      sendDesktopPacket(DESKTOP_TROT_RESPONSE, out, sizeof(out));
      return;
    }

    case DESKTOP_SET_DRIVE: {
      if (payloadLen != 2 * sizeof(float)) {
        sendDesktopAck(type, ACK_BAD_LENGTH);
        return;
      }
      float v[2];
      memcpy(v, payload, sizeof(v));
      if (!isfinite(v[0]) || !isfinite(v[1])) { sendDesktopAck(type, ACK_BAD_VALUE); return; }
      g_driveSpeed = clampRange(v[0], -1.0f, 1.0f);
      g_driveTurn  = clampRange(v[1], -1.0f, 1.0f);
      sendDesktopAck(type, ACK_OK);
      return;
    }

    case DESKTOP_SAVE_LOOP:
      if (!saveLoopFromDesktop(payload, payloadLen)) {
        sendDesktopAck(type, ACK_BAD_VALUE);
        return;
      }
      sendDesktopAck(type, ACK_OK);
      return;
  }
}

// One independent packet parser per wire (USB cable, Bluetooth), so a
// half-received packet on one never corrupts the other.
// (struct DesktopParser lives in demo_types.h)
static DesktopParser g_usbParser = {};
static DesktopParser g_bleParser = {};

static void desktopFeedByte(DesktopParser& p, uint8_t b, uint8_t transport) {
  switch (p.state) {
    case 0:
      if (b == DESKTOP_PACKET_MARKER) p.state = 1;
      break;
    case 1:
      p.packetType = b;
      p.state      = 2;
      break;
    case 2:
      p.payloadLen   = b;
      p.payloadIndex = 0;
      if (p.payloadLen > DESKTOP_MAX_PAYLOAD) { p.state = 0; break; }
      p.state = (p.payloadLen == 0) ? 4 : 3;
      break;
    case 3:
      p.payload[p.payloadIndex++] = b;
      if (p.payloadIndex >= p.payloadLen) p.state = 4;
      break;
    default:
      if (b == desktopChecksum(p.packetType, p.payload, p.payloadLen)) {
        g_replyTransport = transport;
        handleDesktopPacket(p.packetType, p.payload, p.payloadLen);
        g_replyTransport = TRANSPORT_USB;
      }
      p.state = 0;
      break;
  }
}

static void pollDesktopSerial() {
  while (Serial.available() > 0) {
    desktopFeedByte(g_usbParser, uint8_t(Serial.read()), TRANSPORT_USB);
  }
  blePoll();
  int b;
  while ((b = bleRead()) >= 0) {
    desktopFeedByte(g_bleParser, uint8_t(b), TRANSPORT_BLE);
  }
  // Laptop link lost while driving: wind the trot down to standing.
  if (bleTakeDropped() && currentMode == FAST_TROT_MODE) {
    g_driveSpeed = 0.0f;
    g_driveTurn  = 0.0f;
  }
}


// Standing filter/deadband/gains, also used by the demo level-hold.
static bool rigidStandingFilter(int mode) {
  return mode == STANDING_MODE
      || (isDemoMode(mode) && demoWantsBalance());
}

// ===================== Gait phase + getMotorValues ============

// True when AUTO_FOLLOW leg motion should freeze (bubble = stand, ToF = sit).
static bool autoFollowLegsFrozen() {
  return g_bubble_halt || g_tof_halt || (g_sitBlend > 0.01f);
}

static void updateSitBlend() {
  if (g_tof_halt) {
    if (g_sitBlend < 1.0f) {
      g_sitBlend += SIT_BLEND_RAMP;
      if (g_sitBlend > 1.0f) g_sitBlend = 1.0f;
    }
  } else if (g_sitBlend > 0.0f) {
    g_sitBlend -= SIT_BLEND_RAMP;
    if (g_sitBlend < 0.0f) g_sitBlend = 0.0f;
  }
}

// Leg targets while frozen: bubble holds STANDING; ToF arrival eases into
// DOG_SIT. Writes into `out` (8 floats).
static void autoFollowFrozenLegs(float out[8]) {
  if (g_tof_halt || g_sitBlend > 0.01f) {
    const float t = g_sitBlend;
    for (int i = 0; i < 8; i++) {
      out[i] = STANDING_POSITION[i]
             + (DOG_SIT_POSITION[i] - STANDING_POSITION[i]) * t;
    }
    return;
  }
  for (int i = 0; i < 8; i++) {
    out[i] = STANDING_POSITION[i];
  }
}

// Linear interpolation of the gait interval against the Nicla-side
// distance proxy. AUTO_FOLLOW only -- every other mode passes through
// the GUI-calibrated savedLoopIntervalMs verbatim. The lerp is
// clamped so this can only ever slow the robot down: the calibrated
// interval is the hard upper bound on gait rate.
static unsigned long effectiveLoopIntervalMs(int mode, unsigned long nowMs) {
  const unsigned long baseMs = max(20UL, savedLoopIntervalMs);
  if (mode != AUTO_FOLLOW_MODE) {
    return baseMs;
  }
  // Creep can't be FASTER than the calibrated speed. If the user has
  // tuned the GUI slower than SPEED_CREEP_MS already, there's nothing
  // to slow down to and AUTO_FOLLOW just walks at the calibrated pace.
  const unsigned long creepMs = max(baseMs, SPEED_CREEP_MS);
  const uint8_t       size    = visionEffectiveSize(nowMs);
  // size == 0 means "no candidate / stale link". Default to full
  // speed: if the link is genuinely stale, the upstream auto-demote
  // has already kicked us out of AUTO_FOLLOW anyway, so the only way
  // to reach this branch with size == 0 is a momentary detection
  // dropout. Best-effort answer is "keep walking at calibrated pace
  // until we hear otherwise."
  if (size == 0 || size <= SPEED_FAR_SIZE) return baseMs;
  if (size >= SPEED_NEAR_SIZE)             return creepMs;
  const float t = float(size - SPEED_FAR_SIZE)
                / float(SPEED_NEAR_SIZE - SPEED_FAR_SIZE);
  const float lerped = float(baseMs) + t * float(creepMs - baseMs);
  return (unsigned long)(lerped + 0.5f);
}

static void resetAutoFollowPhase() {
  g_autoFollowPhase      = 0.0f;
  g_autoFollowLastTickMs = 0;
}

static void advanceAutoFollowPhase(unsigned long nowMs) {
  if (g_autoFollowLastTickMs == 0) {
    g_autoFollowLastTickMs = nowMs;
    return;
  }
  const unsigned long dtMs = nowMs - g_autoFollowLastTickMs;
  g_autoFollowLastTickMs = nowMs;
  if (dtMs == 0) return;
  const unsigned long intervalMs = effectiveLoopIntervalMs(AUTO_FOLLOW_MODE, nowMs);
  const float dphase = float(dtMs) / float(intervalMs);
  g_autoFollowPhase += dphase;
  // Wrap (not modulo) so we don't lose the fractional part. A
  // pathologically large dt could in theory wrap multiple cycles;
  // the while loop handles that.
  while (g_autoFollowPhase >= float(SAVED_LOOP_FRAMES)) {
    g_autoFollowPhase -= float(SAVED_LOOP_FRAMES);
  }
}

static void updateSavedLoopState(unsigned long nowMs) {
  static int lastModeForLoop = HOME_MODE;
  if (currentMode != lastModeForLoop) {
    lastModeForLoop = currentMode;
    currentGaitIndex      = 0;
    currentSavedLoopIndex = 0;
    if (isSavedLoopMode(currentMode)) {
      lastGaitTime = nowMs;
    }
    if (currentMode == AUTO_FOLLOW_MODE) {
      resetAutoFollowPhase();
    }
  }
  if (!isSavedLoopMode(currentMode)) {
    currentGaitIndex      = 0;
    currentSavedLoopIndex = 0;
    return;
  }
  if (currentMode == AUTO_FOLLOW_MODE) {
    // Bubble engaged: pin phase at frame 0 (standing pose) so the
    // release resumes cleanly with no mid-cycle jerk.
    // Bubble or ToF halt: pin phase at frame 0 (standing pose).
    if (autoFollowLegsFrozen()) {
      g_autoFollowPhase      = 0.0f;
      g_autoFollowLastTickMs = nowMs;
      currentGaitIndex       = 0;
      currentSavedLoopIndex  = 0;
      return;
    }
    advanceAutoFollowPhase(nowMs);
    currentSavedLoopIndex = int(g_autoFollowPhase) % SAVED_LOOP_FRAMES;
    currentGaitIndex      = currentSavedLoopIndex;
    return;
  }
  const unsigned long intervalMs = max(20UL, savedLoopIntervalMs);
  const unsigned long elapsedMs  = nowMs - lastGaitTime;
  currentSavedLoopIndex = int((elapsedMs / intervalMs) % SAVED_LOOP_FRAMES);
  currentGaitIndex      = currentSavedLoopIndex;
}

// Returns a pointer to an 8-element float array of leg targets for
// the given mode. The pointer is always to a static buffer; the
// caller copies before mutating.
//
// AUTO_FOLLOW: same straight-loop interpolation as STRAIGHT_LOOP,
// then `applyTurnProfileV2` blends in the live turn_gain so the
// straight gait curves toward whatever the neck is pointed at.
const float* getMotorValues(int mode, unsigned long nowMs) {
  switch (mode) {
    case HOME_MODE:
      return HOME_POSITION;

    case STANDING_MODE:
      if (g_standBlendStartMs != 0) {
        const unsigned long t = nowMs - g_standBlendStartMs;
        if (t >= STAND_BLEND_MS) {
          g_standBlendStartMs = 0;
        } else {
          float u = float(t) / float(STAND_BLEND_MS);
          u = u * u * (3.0f - 2.0f * u);
          for (int i = 0; i < 8; i++) {
            interpolatedSavedLoopFrame[i] = g_standBlendFrom[i]
                + (STANDING_POSITION[i] - g_standBlendFrom[i]) * u;
          }
          return interpolatedSavedLoopFrame;
        }
      }
      return STANDING_POSITION;

    case STRAIGHT_LOOP_MODE:
    case RIGHT_LOOP_MODE:
    case LEFT_LOOP_MODE: {
      float (*frames)[8] = savedLoopForMode(mode);
      const unsigned long intervalMs   = max(20UL, savedLoopIntervalMs);
      const unsigned long elapsedMs    = nowMs - lastGaitTime;
      const int           frameIndex   = int((elapsedMs / intervalMs) % SAVED_LOOP_FRAMES);
      const int           nextFrameIdx = (frameIndex + 1) % SAVED_LOOP_FRAMES;
      const float         blend        = float(elapsedMs % intervalMs) / float(intervalMs);
      for (int i = 0; i < 8; i++) {
        const float a = frames[frameIndex][i];
        const float b = frames[nextFrameIdx][i];
        interpolatedSavedLoopFrame[i] = a + ((b - a) * blend);
      }
      return interpolatedSavedLoopFrame;
    }

    case FAST_TROT_MODE: {
      const float sideL = clampRange(g_driveSpeed + g_driveTurn, -1.0f, 1.0f);
      const float sideR = clampRange(g_driveSpeed - g_driveTurn, -1.0f, 1.0f);
      const bool  moving = fabsf(sideL) > 0.02f || fabsf(sideR) > 0.02f;
      trotSetDrive(moving ? 1.0f : 0.0f, sideL, sideR);
      trotUpdate(nowMs, 0);
      trotFrame(STANDING_POSITION, interpolatedSavedLoopFrame);
      commandedNeckAngle = 95.0f;   // look straight ahead while testing gait
      return interpolatedSavedLoopFrame;
    }

    case DEMO_SEEK_MODE:
    case DEMO_TRICKS_MODE:
    case ACT_SPIN_CW_MODE:
    case ACT_SPIN_CCW_MODE:
    case ACT_SHAKE_MODE:
    case ACT_SIT_MODE:
    case ACT_SEARCH_MODE:
    case ACT_BALANCE_MODE:
      demoUpdate(nowMs, interpolatedSavedLoopFrame);
      return interpolatedSavedLoopFrame;

    case AUTO_FOLLOW_MODE: {
      // ToF arrival (blue on Nicla): ease into dog sit. Bubble-only: stand.
      if (autoFollowLegsFrozen()) {
        trotReset();   // fast trot re-ramps smoothly on release
        autoFollowFrozenLegs(interpolatedSavedLoopFrame);
        return interpolatedSavedLoopFrame;
      }
      if (USE_FAST_TROT_IN_AUTO_FOLLOW) {
        // Same steering + distance slow-down as the keyframe path, but
        // applied to the procedural trot: stretch the cycle by the same
        // ratio the keyframe interval would be stretched, and bend the
        // trot with per-side stride.
        const unsigned long baseMs = max(20UL, savedLoopIntervalMs);
        const unsigned long effMs  = effectiveLoopIntervalMs(AUTO_FOLLOW_MODE, nowMs);
        const float stretch = float(effMs) / float(baseMs);
        const uint16_t cycle = uint16_t(min(2000.0f, float(trotGetParams().cycleMs) * stretch));
        const float g = computeTurnGain(commandedNeckAngle);
        trotSetDrive(1.0f, 1.0f + TROT_STEER_K * g, 1.0f - TROT_STEER_K * g);
        trotUpdate(nowMs, cycle);
        trotFrame(STANDING_POSITION, interpolatedSavedLoopFrame);
        return interpolatedSavedLoopFrame;
      }
      // Phase-preserving frame read. g_autoFollowPhase is advanced
      // by updateSavedLoopState() above, with the variable interval
      // from effectiveLoopIntervalMs() baked in. Read it directly
      // here so the displayed frame matches the gait clock exactly.
      int frameIndex = int(g_autoFollowPhase);
      if (frameIndex < 0) frameIndex = 0;
      if (frameIndex >= SAVED_LOOP_FRAMES) frameIndex = frameIndex % SAVED_LOOP_FRAMES;
      const int   nextFrameIdx = (frameIndex + 1) % SAVED_LOOP_FRAMES;
      float       blend        = g_autoFollowPhase - float(frameIndex);
      if (blend < 0.0f) blend = 0.0f;
      if (blend > 1.0f) blend = 1.0f;
      float baseFrame[8];
      for (int i = 0; i < 8; i++) {
        const float a = savedStraightFrames[frameIndex][i];
        const float b = savedStraightFrames[nextFrameIdx][i];
        baseFrame[i] = a + ((b - a) * blend);
      }
      // ...then steered live by the neck-derived turn_gain.
      const float turnGain = computeTurnGain(commandedNeckAngle);
      applyTurnProfileV2(baseFrame, STANDING_POSITION, turnGain,
                         interpolatedSavedLoopFrame);
      return interpolatedSavedLoopFrame;
    }

    case DESKTOP_BALANCE_MODE:
      return desktopStreamActive ? desktopBaseFrame : STANDING_POSITION;
  }
  return STANDING_POSITION;
}


// =========================== setup =============================

void setup() {
  Serial.begin(115200);

  // The Nano 33 BLE Rev2's USB CDC needs a moment to enumerate after
  // reset. Without this wait the banner is fired into a buffer that
  // the host serial monitor isn't reading yet and gets silently
  // lost. Cap the wait so the sketch still runs if no monitor is
  // attached (e.g. on battery).
  unsigned long t0 = millis();
  while (!Serial && (millis() - t0) < 2500) {
    delay(10);
  }
  delay(100);

  if (!IMU.begin()) {
    // Without the IMU the PD balance branch crashes on every loop
    // pass. Fail loudly here rather than silently feed garbage to
    // the legs.
    while (1) { }
  }

  if (!setupSerial()) {
    while (1) { }
  }
  setupNiclaLink();
  neckInit();
  resetTurnGain();
  loadSavedLoopFromEeprom();
  ledInit();
  trotLoadFromKv();
  loadBalanceMemory();
  balanceLog.load();

  bleInit();

  // Power-on program (saved from the GUI). Anything except "vision
  // follow" counts as a manual override so a real vision lock can't
  // hijack the demo or make a standing robot wander off.
  loadBootProgram();
  if (!validBootProgram(g_bootProgram)) g_bootProgram = DEFAULT_BOOT_PROGRAM;
  if (g_bootProgram == AUTO_FOLLOW_MODE) {
    autoLockedByUser = false;          // V2 behaviour: stand, then follow on lock
  } else {
    autoLockedByUser = true;
    if (g_bootProgram != BOOT_STAND) enterMode(g_bootProgram, millis());
  }

  if (Serial) {
    Serial.println();
    Serial.println("=== Automoton V2 - Nano brain ===");
    Serial.println("=== DEMOS fork ===");
    Serial.println("modes: 0=HOME 1=STANDING 2=STRAIGHT 3=RIGHT 4=LEFT 5=DESKTOP 6=AUTO_FOLLOW 7=FAST_TROT 8=DEMO_SEEK 9=DEMO_TRICKS");
    Serial.print  ("boot mode: ");
    Serial.print  (currentMode);
    Serial.print  ("  power-on program: ");
    Serial.println(g_bootProgram);
    Serial.print  ("bluetooth: ");
    Serial.println(bleReady() ? "advertising as Automoton" : "FAILED to start");
    Serial.print  ("IMU balance in AUTO_FOLLOW: ");
    Serial.println(ENABLE_IMU_BALANCE_IN_AUTO_FOLLOW ? "ENABLED" : "DISABLED (milestone 1)");
  }
}


// =========================== loop ==============================

void loop() {
  pollDesktopSerial();
  pollNiclaUart();
  neckUpdate();

  const unsigned long nowMs = millis();
  currentTime = nowMs;

  // LED scenes belong to the demos only; everywhere else the Nicla's
  // own vision LEDs (red/green/blue) are the source of truth.
  if (!isDemoMode(currentMode) && ledGet() != SCENE_RELEASE) {
    ledSet(SCENE_RELEASE);
  }
  ledUpdate(nowMs);

  // ---- Desktop frame staleness watchdog --------------------------
  if (desktopStreamActive && (nowMs - lastDesktopFrameMs) > DESKTOP_FRAME_TIMEOUT_MS) {
    desktopStreamActive = false;
    if (currentMode == DESKTOP_BALANCE_MODE) {
      currentMode = STANDING_MODE;
    }
  }

  // ---- Vision-driven mode auto-promote/demote --------------------
  // Disabled once the user has manually overridden the mode from the
  // desktop GUI (see autoLockedByUser). Until then, confirmed TAG_TRACK
  // (status=1 AND cx!=128) pushes us into AUTO_FOLLOW; lock loss demotes.
  if (!autoLockedByUser) {
    const bool freshLock = neckHaveConfirmedTrack(nowMs);
    if (freshLock && currentMode == STANDING_MODE) {
      currentMode  = AUTO_FOLLOW_MODE;
      lastGaitTime = nowMs;     // start the gait phase at frame 0
      resetTurnGain();
      resetAutoFollowPhase();
      g_bubble_halt          = false;
      g_bubbleReleaseSinceMs = 0;
      g_tof_halt             = false;
      g_sitBlend             = 0.0f;
      g_lostSinceMs          = 0;
    } else if (currentMode == AUTO_FOLLOW_MODE) {
      if (freshLock) {
        // Lock present (or just restored). If we were in the
        // recovery grace window, clear the turn_gain override so
        // neck-driven steering resumes immediately.
        if (g_lostSinceMs != 0) {
          clearTurnGainOverride();
          g_lostSinceMs = 0;
        }
      } else {
        // No fresh lock.
        if (g_lostSinceMs == 0) {
          // Edge: lock just lost. Snapshot turn_gain at LOST_PIVOT_GAIN
          // strength and pin it via the override. The robot keeps
          // walking and pivoting in the last-known direction during
          // the grace window.
          g_lostSinceMs = nowMs;
          setTurnGainOverride(currentTurnGain() * LOST_PIVOT_GAIN);
        } else if ((nowMs - g_lostSinceMs) > LOST_GRACE_MS) {
          // Grace expired -- demote to STANDING as the original
          // behavior. Clear all AUTO_FOLLOW-only state.
          currentMode  = STANDING_MODE;
          resetTurnGain();           // also clears the override
          g_lostSinceMs          = 0;
          g_bubble_halt          = false;
          g_bubbleReleaseSinceMs = 0;
          g_tof_halt             = false;
          g_sitBlend             = 0.0f;
        }
        // Otherwise: inside the grace window, stay in AUTO_FOLLOW
        // with the override in effect. No further action this loop.
      }
    }
  }

  // ---- Personal bubble (AUTO_FOLLOW only) ------------------------
  // Sticky engage at BUBBLE_HALT_SIZE. Release requires sustained
  // low-size readings (BUBBLE_RELEASE_SUSTAIN_MS) so a momentary
  // size drop from frame clipping or vision noise doesn't unfreeze
  // the robot. Outside AUTO_FOLLOW we hard-clear so no stale state
  // carries into the next entry.
  if (currentMode == AUTO_FOLLOW_MODE) {
    const uint8_t sizeNow = visionEffectiveSize(nowMs);
    if (g_bubble_halt) {
      const uint8_t releaseAt = (BUBBLE_HALT_SIZE > BUBBLE_HYSTERESIS)
                                  ? (uint8_t)(BUBBLE_HALT_SIZE - BUBBLE_HYSTERESIS)
                                  : 0;
      if (sizeNow == 0) {
        // No info / stale link: don't unfreeze on a detection
        // dropout. Reset the release timer; the lost-target
        // recovery upstream will demote to STANDING after
        // LOST_GRACE_MS if the lock stays gone, and that clears the
        // bubble as part of the demote.
        g_bubbleReleaseSinceMs = 0;
      } else if (sizeNow >= releaseAt) {
        // Still close (or got closer). Reset release timer.
        g_bubbleReleaseSinceMs = 0;
      } else {
        // Size dropped below release threshold. Could be "iPad
        // moved comfortably away" (real release) or "iPad is so
        // close it's clipping out of frame" (must NOT release).
        // Require the low reading to persist for the sustain
        // period before unfreezing.
        if (g_bubbleReleaseSinceMs == 0) {
          g_bubbleReleaseSinceMs = nowMs;
        } else if ((nowMs - g_bubbleReleaseSinceMs) >= BUBBLE_RELEASE_SUSTAIN_MS) {
          g_bubble_halt          = false;
          g_bubbleReleaseSinceMs = 0;
        }
      }
    } else if (sizeNow >= BUBBLE_HALT_SIZE) {
      g_bubble_halt          = true;
      g_bubbleReleaseSinceMs = 0;
    }
  } else {
    g_bubble_halt          = false;
    g_bubbleReleaseSinceMs = 0;
  }

  // ---- ToF close halt (AUTO_FOLLOW + vision lock) ----------------
  // Nicla asserts tof_close when onboard VL53L1X <= 1 ft during
  // TAG_TRACK (blue LED flashing on Nicla). Immediate leg freeze;
  // clears when Nicla drops the flag (iPad beyond release range).
  if (currentMode == AUTO_FOLLOW_MODE && neckHaveConfirmedTrack(nowMs)) {
    g_tof_halt = visionEffectiveTofClose(nowMs);
  } else {
    g_tof_halt = false;
  }

  updateSitBlend();

  updateSavedLoopState(nowMs);

  // Take a coherent sample before the demo evaluates freshness and tilt.
  // Never refresh the timestamp for partial reads or feed NaNs to the mixer.
  bool freshMotion=false;
  if(currentMode!=HOME_MODE && IMU.gyroscopeAvailable() && IMU.accelerationAvailable()) {
    float x,y,z,a,b,c;
    if(IMU.readGyroscope(x,y,z) && IMU.readAcceleration(a,b,c)) {
      if(isfinite(x) && isfinite(y) && isfinite(z) && isfinite(a) && isfinite(b) && isfinite(c)) {
        gx=x; gy=y; gz=z; ax=a; ay=b; az=c;
        balImuMs=nowMs;
        balImuReady=freshMotion=true;
      } else balImuReady=false;
    }
  }
  const bool firstFrame=previousTime==0;
  const unsigned long dt_ms=firstFrame ? 0 : currentTime-previousTime;
  if(currentMode!=HOME_MODE) previousTime=currentTime;
  // Cap dt: after HOME (which skips this code) the first sample would
  // otherwise be integrated over the whole time spent in HOME.
  const float dt   = (dt_ms > 50.0f ? 50.0f : dt_ms) / 1000.0f;

  // ---- Complementary filter on pitch + roll ----------------------
  const float pitchAcceleration = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
  const float rollAcceleration  = atan2f(ay, az)                       * 180.0f / PI;

  float pitchGyroscope = previousPitch + gy * dt;
  float rollGyroscope  = previousRoll  + gx * dt;

  const bool lifting = currentMode == ACT_BALANCE_MODE && demoTwoLegBalance();
  // Keep sub-deadband increments in the integrator during lift. The
  // output deadband below still suppresses small servo corrections.
  if (rigidStandingFilter(currentMode) && !lifting) {
    if (fabs(pitchGyroscope) < STANDING_DEADBAND) pitchGyroscope = 0;
    if (fabs(rollGyroscope)  < STANDING_DEADBAND) rollGyroscope  = 0;
  } else if (currentMode == DESKTOP_BALANCE_MODE) {
    if (fabs(pitchGyroscope) < DEADBAND) pitchGyroscope = 0;
    if (fabs(rollGyroscope)  < DEADBAND) rollGyroscope  = 0;
  } else if (isSavedLoopMode(currentMode)) {
    if (fabs(pitchGyroscope) < GALLOP_DEADBAND) pitchGyroscope = 0;
    if (fabs(rollGyroscope)  < GALLOP_DEADBAND) rollGyroscope  = 0;
  }

  // The fast loop can revisit a single acceleration sample many times.
  // During balance, fuse each new sample once so a landing shock does
  // not act like a sustained lean. Gyro integration still runs each tick.
  const float activeEffectiveness = lifting ? (freshMotion ? 0.96f : 1.0f) :
      (rigidStandingFilter(currentMode) ? STANDING_EFFECTIVENESS : effectiveness);
  filteredPitch = activeEffectiveness * pitchGyroscope + (1 - activeEffectiveness) * pitchAcceleration;
  filteredRoll  = activeEffectiveness * rollGyroscope  + (1 - activeEffectiveness) * rollAcceleration;

  if(currentMode==ACT_BALANCE_MODE && dt_ms>120 && lifting)
    balLoopStall=true;
  else balLoopStall=false;

  const float* base = getMotorValues(currentMode, nowMs);
  float target[8];
  for (int i = 0; i < 8; i++) lastBasePose[i] = target[i] = base[i];

  // A finished action hands back to STANDING. Its last frame is the
  // standing pose, and the neck carries on from where the action left
  // it, so the hand-over is seamless.
  if (isDemoMode(currentMode) && demoTakeDone()) {
    neckSetAngle(commandedNeckAngle);
    enterMode(STANDING_MODE, nowMs);
  }

  // ---- HOME has no balance and is exempt from the rest -----------
  if (currentMode == HOME_MODE) {
    sendRobotValues(target, (uint8_t)constrain(int(round(commandedNeckAngle)), 0, 180));
    return;
  }

  if(firstFrame) {
    sendRobotValues(target, (uint8_t)constrain(int(round(commandedNeckAngle)), 0, 180));
    return;
  }
  // ---- balanceEnabled decision per mode --------------------------
  bool balanceEnabled = false;
  if (currentMode == STANDING_MODE || currentMode == DESKTOP_BALANCE_MODE) {
    balanceEnabled = true;
  } else if (currentMode == STRAIGHT_LOOP_MODE
          || currentMode == RIGHT_LOOP_MODE
          || currentMode == LEFT_LOOP_MODE) {
    // GUI's stance-phase gating: balance only on the frames where
    // all four feet are down.
    balanceEnabled = (currentGaitIndex == 0
                  || currentGaitIndex == (SAVED_LOOP_FRAMES / 2));
  } else if (isDemoMode(currentMode)) {
    balanceEnabled = demoWantsBalance();   // level-hold, search pauses, balance trick
  } else if (currentMode == AUTO_FOLLOW_MODE) {
    if (ENABLE_IMU_BALANCE_IN_AUTO_FOLLOW && !USE_FAST_TROT_IN_AUTO_FOLLOW) {
      balanceEnabled = (currentGaitIndex == 0
                    || currentGaitIndex == (SAVED_LOOP_FRAMES / 2));
    } else {
      balanceEnabled = false;  // milestone 1 default
    }
  }

  float pitchError = balanceTarget - filteredPitch;
  float rollError  = balanceTarget - filteredRoll;

  if (!balanceEnabled) {
    pitchError = 0.0f;
    rollError  = 0.0f;
  }

  if (rigidStandingFilter(currentMode)) {
    if (fabs(pitchError) < STANDING_DEADBAND) pitchError = 0.0f;
    if (fabs(rollError)  < STANDING_DEADBAND) rollError  = 0.0f;
  } else if (currentMode == DESKTOP_BALANCE_MODE) {
    if (fabs(pitchError) < DEADBAND) pitchError = 0.0f;
    if (fabs(rollError)  < DEADBAND) rollError  = 0.0f;
  } else if (isSavedLoopMode(currentMode)) {
    if (abs(pitchError) < GALLOP_DEADBAND) pitchError = 0.0f;
    if (abs(rollError)  < GALLOP_DEADBAND) rollError  = 0.0f;
  }

  // Demo level-hold uses the bench-tuned standing controller.
  const bool rigidStanding = rigidStandingFilter(currentMode);
  const bool twoLeg = isDemoMode(currentMode) && demoTwoLegBalance();
  float activeKpPitch = rigidStanding ? STANDING_KP_PITCH : Kp_pitch;
  float activeKdPitch = rigidStanding ? STANDING_KD_PITCH : Kd_pitch;
  float activeKpRoll  = rigidStanding ? STANDING_KP_ROLL  : Kp_roll;
  float activeKdRoll  = rigidStanding ? STANDING_KD_ROLL  : Kd_roll;
  float activeMaxOffset =
      rigidStanding ? STANDING_MAX_OFFSET : MAX_OFFSET;

  // Low-passed gyro for the two-leg D term (tracked every loop so it is
  // warm when the balance starts).
  if (!lifting || freshMotion) {
    balanceGxF += BALANCE_GYRO_LPF * (gx - balanceGxF);
    balanceGyF += BALANCE_GYRO_LPF * (gy - balanceGyF);
  }
  float dGx = gx, dGy = gy;
  if (twoLeg) {
    // Starts at the gentle standing gains and stiffens as the legs rise.
    const float b = demoTwoLegBlend();
    activeKpPitch = STANDING_KP_PITCH + (BALANCE_KP - STANDING_KP_PITCH) * b;
    activeKpRoll  = STANDING_KP_ROLL  + (BALANCE_KP - STANDING_KP_ROLL)  * b;
    activeKdPitch = STANDING_KD_PITCH + (BALANCE_KD - STANDING_KD_PITCH) * b;
    activeKdRoll  = STANDING_KD_ROLL  + (BALANCE_KD - STANDING_KD_ROLL)  * b;
    activeMaxOffset = BALANCE_MAX_OFFSET;
    dGx = balanceGxF;
    dGy = balanceGyF;
  }

  // Integral accumulates only while standing; reset on any other mode so
  // a stale offset never carries into walking or desktop balance.
  const bool testingSole = currentMode == ACT_BALANCE_MODE && demoSoleTesting();
  if (rigidStanding && !twoLeg && !testingSole) {
    standingIntegralPitch += STANDING_KI * pitchError * dt;
    standingIntegralRoll  += STANDING_KI * rollError  * dt;
    if (standingIntegralPitch >  STANDING_INTEGRAL_MAX) standingIntegralPitch =  STANDING_INTEGRAL_MAX;
    if (standingIntegralPitch < -STANDING_INTEGRAL_MAX) standingIntegralPitch = -STANDING_INTEGRAL_MAX;
    if (standingIntegralRoll  >  STANDING_INTEGRAL_MAX) standingIntegralRoll  =  STANDING_INTEGRAL_MAX;
    if (standingIntegralRoll  < -STANDING_INTEGRAL_MAX) standingIntegralRoll  = -STANDING_INTEGRAL_MAX;
  } else if (!twoLeg && !testingSole) {
    // Freeze the four-foot trim during lift. Dropping it abruptly can
    // tilt the body at the instant we start unloading the diagonal.
    standingIntegralPitch = 0.0f;
    standingIntegralRoll  = 0.0f;
  }

  const float correctionPitch =
      activeKpPitch * pitchError - activeKdPitch * dGy + standingIntegralPitch;
  const float correctionRoll =
      activeKpRoll * rollError - activeKdRoll * dGx + standingIntegralRoll;
  lastPitchError      = pitchError;
  lastRollError       = rollError;
  lastCorrectionPitch = correctionPitch;
  lastCorrectionRoll  = correctionRoll;

  // ---- Per-servo offset from pitch/roll PD -----------------------
  for (int i = 0; i < 8; i++) {
    const float wPitch = pitchWeight[i];
    const float wRoll  = rollWeight[i];
    const float upBack = pitchSign[i] * wPitch * correctionPitch
                       + rollSign[i]  * wRoll  * correctionRoll;
    float offset = motorsUpBack[i] * upBack;
    if (offset >  activeMaxOffset) offset =  activeMaxOffset;
    if (offset < -activeMaxOffset) offset = -activeMaxOffset;
    // Do not let the four-foot PD drive an airborne leg into its
    // end stop or oppose its swing. Restore authority on touchdown.
    if (twoLeg) offset *= 1.0f - demoAirFraction(i);
    motorOffsets[i] = offset;
  }

  // ---- Final leg targets = gait + balance, clamped 0..180 --------
  float finalTarget[8];
  for (int i = 0; i < 8; i++) {
    float v = target[i] + motorOffsets[i];
    if (v <   0.0f) v =   0.0f;
    if (v > 180.0f) v = 180.0f;
    finalTarget[i] = v;
  }

  // ---- Ship 8 legs + 1 neck to the Uno ---------------------------
  const uint8_t neckByte = (uint8_t)constrain(int(round(commandedNeckAngle)), 0, 180);
  sendRobotValues(finalTarget, neckByte);
  recordBalanceFrame(nowMs,currentMode==ACT_BALANCE_MODE,finalTarget);

  if (currentMode == STANDING_MODE && !g_standBlendStartMs)
    flushBalanceMemory(nowMs);
  if ((currentMode==STANDING_MODE && !g_standBlendStartMs) || currentMode==HOME_MODE)
    balanceLog.flush(nowMs);

  previousPitch = filteredPitch;
  previousRoll  = filteredRoll;

  // ---- Rate-limited USB CDC debug --------------------------------
  static uint32_t lastDebugMs = 0;
  if (balanceLog.reading && nowMs-balanceLog.polled>1500) balanceLog.reading=false;
  if (Serial && !balanceLog.reading && (nowMs - lastDebugMs) >= 1000) {
    lastDebugMs = nowMs;
    Serial.print("mode=");      Serial.print(currentMode);
    Serial.print(" auto_lock="); Serial.print(autoLockedByUser ? 1 : 0);
    Serial.print(" vis_status=");Serial.print(g_vision_status);
    Serial.print(" cx=");        Serial.print(g_vision_cx_norm);
    Serial.print(" size=");      Serial.print(g_vision_size_norm);
    Serial.print(" bubble=");    Serial.print(g_bubble_halt ? 1 : 0);
    Serial.print(" tof_halt=");   Serial.print(g_tof_halt ? 1 : 0);
    Serial.print(" sit=");        Serial.print(g_sitBlend, 2);
    Serial.print(" int_ms=");    Serial.print(effectiveLoopIntervalMs(currentMode, nowMs));
    Serial.print(" lost_ms=");   Serial.print(g_lostSinceMs == 0 ? 0UL : (nowMs - g_lostSinceMs));
    Serial.print(" frames=");    Serial.print(g_vision_frame_count);
    Serial.print(" neck=");      Serial.print(int(round(commandedNeckAngle)));
    Serial.print(" turn_gain="); Serial.print(currentTurnGain(), 3);
    if (twoLeg || testingSole) printBalanceState();
    Serial.print(" demo_step="); Serial.print(demoCurrentStep());
    Serial.print(" gait=");      Serial.print(trotGaitKind() ? "crawl" : "trot");
    Serial.print(" trot_cyc=");  Serial.print(trotCyclesCompleted());
    Serial.print(" ble=");       Serial.println(bleState());
  }
}
