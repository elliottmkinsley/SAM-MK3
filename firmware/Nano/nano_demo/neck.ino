// Automoton V2 - Nano: neck PD controller.
//
// Ported from Automoton V1's Uno neck FSM
// (Automoton_V1/Uno/main/neck.ino). The math is unchanged. What
// changed is the output side: V1 owned the physical neck servo and
// did `neckServo.write(angle)` here. In V2 the physical servo is
// still on Uno D3 but the Uno is a dumb servo writer -- so this code
// computes `commandedNeckAngle` as a Nano-local float, and the
// outbound 9-value frame in comms.ino ships it to the Uno as the 9th
// servo byte every loop iteration.
//
// FSM:
//   SWEEP : no fresh status=1 packet from Nicla. Ramp neckAngle
//           between NECK_MIN and NECK_MAX at SWEEP_RATE_DPS, bouncing
//           at the endpoints.
//   TRACK : fresh status=1 within LOST_TIMEOUT_MS. Run a velocity-
//           form PD controller on a low-pass-filtered cx_norm:
//             filt_cx   <- TRACK_LPF_ALPHA*raw + (1-alpha)*filt_cx
//                          (advanced only on NEW packet, never per tick)
//             error     = filt_cx - 128
//             dErr/dt   = (error - prev_error) / dt_packet
//             rate      = TRACK_SIGN * (TRACK_KP*error + TRACK_KD*dErr/dt)
//             rate      = clamp(rate, +/- TRACK_MAX_RATE_DPS)
//             neckAngle += rate * dt_tick
//
// The D term is mandatory; the perception loop has ~90-110 ms of dead
// time and pure P at any usable KP limit-cycles visibly. The LPF
// rejects blob-centroid jitter and gait-induced body sway.
//
// All tunable constants are TOP-OF-FILE so they can be re-tuned and
// reflashed without diving into the FSM. The values are inherited
// verbatim from the bench-validated V1 numbers (see
// Automoton_V1/Uno/main/main.ino, lines 32..105).
//
// TRACK_SIGN convention: the physical servo direction depends on how
// the camera is mounted on the neck. V1 settled on -1 after first
// power-on. If V2 first power-on shows the neck panning AWAY from the
// iPad, flip this from -1 to +1 and reflash. Single-character edit.

// Forward decl for the Nicla packet timestamp owned by
// vision_link.ino. The Arduino IDE concatenates .ino files in
// "main first, then alphabetical" order, so vision_link.ino is
// processed AFTER this file -- without the extern, the IDE won't
// see g_vision_packet_ms at compile time. Functions get an
// auto-generated prototype across .ino files; variables do not.
extern uint32_t g_vision_packet_ms;

// DEBUG / DIAGNOSTIC TOGGLE.
// When true, the neck servo is pinned at NECK_CENTER every loop pass
// regardless of vision state. Two intended uses:
//   1. Check whether the neck is MECHANICALLY centered. Put the iPad
//      directly in front of the robot, set NECK_FORCE_STRAIGHT = true,
//      reflash. The iPad should now sit dead-center in the Nicla's
//      live preview. If it doesn't, the camera is mounted off-axis
//      and the iPad will keep appearing slightly to one side, which
//      is exactly the condition that biases AUTO_FOLLOW's steering.
//   2. Confirm AUTO_FOLLOW walks a perfectly straight line in the
//      absence of steering input. Side effect of pinning the neck is
//      that steering.ino computes turn_gain = (commandedNeckAngle -
//      NECK_CENTER) = 0, so the body never curves. If the robot
//      STILL veers with this true, the bias is downstream (gait
//      asymmetry, leg calibration, or floor tilt), not the neck PD.
// Leave false for normal autonomy.
static const bool          NECK_FORCE_STRAIGHT  = false;

static const uint8_t       NECK_NORM_CENTER     = 128;

static const float         NECK_CENTER          = 95.0f;
static const float         NECK_MIN             = 0.0f;
static const float         NECK_MAX             = 180.0f;
static const float         SWEEP_RATE_DPS       = 60.0f;
static const int8_t        TRACK_SIGN           = -1;
static const float         TRACK_KP             = 0.6f;
static const float         TRACK_KD             = 0.15f;
static const float         TRACK_LPF_ALPHA      = 0.4f;
static const uint8_t       TRACK_DEADBAND_NORM  = 10;
static const float         TRACK_MAX_RATE_DPS   = 180.0f;
static const unsigned long LOST_TIMEOUT_MS      = 1200;

// FSM + integrator state. All file-scope so the integration is sticky
// across ticks but private to this translation unit.
static float        neckAngle              = NECK_CENTER;
static int8_t       sweepDir               = +1;
static unsigned long lastNeckTickMs        = 0;
static bool         wasTrackingLastTick    = false;
static int8_t       lastTrackDir           = 0;     // sign of last TRACK delta

// PD + LPF state. Updated only on NEW packet arrival, identified by
// g_vision_packet_ms changing.
static float        filt_cx                = (float)NECK_NORM_CENTER;
static uint32_t     lastFilteredPacketMs   = 0;
static float        lastFilteredError      = 0.0f;
static uint32_t     lastDerivPacketMs      = 0;
static float        dError_per_sec         = 0.0f;

// Public output: the commanded neck angle in degrees. Consumed by
// comms.ino (shipped to the Uno) and by steering.ino (used as the
// heading-error source).
float commandedNeckAngle = NECK_CENTER;

void neckInit() {
  neckAngle              = NECK_CENTER;
  sweepDir               = +1;
  lastTrackDir           = 0;
  wasTrackingLastTick    = false;
  lastNeckTickMs         = millis();

  filt_cx                = (float)NECK_NORM_CENTER;
  lastFilteredPacketMs   = 0;
  lastFilteredError      = 0.0f;
  lastDerivPacketMs      = 0;
  dError_per_sec         = 0.0f;

  commandedNeckAngle     = NECK_CENTER;
}

void neckUpdate() {
  const unsigned long now = millis();
  unsigned long dt_ms = now - lastNeckTickMs;
  if (dt_ms == 0) {
    return;
  }
  lastNeckTickMs = now;
  const float dt = (float)dt_ms / 1000.0f;

  // Snapshot vision state (stale-link guard already applied by the
  // visionEffective* accessors).
  const uint8_t  status  = visionEffectiveStatus(now);
  const uint8_t  cx_norm = visionEffectiveCx(now);
  const uint32_t pkt_ms  = g_vision_packet_ms;

  const bool haveRecentLock =
      (status != 0) && (pkt_ms != 0) && ((now - pkt_ms) <= LOST_TIMEOUT_MS);

  if (haveRecentLock) {
    // SWEEP -> TRACK edge: warm-start the filter with the current raw
    // value and zero the derivative bookkeeping. Without this, the
    // first new packet blends against whatever filt_cx and
    // dError_per_sec were left over from the previous track session
    // and produces a one-frame velocity glitch.
    if (!wasTrackingLastTick) {
      filt_cx              = (float)cx_norm;
      lastFilteredError    = filt_cx - (float)NECK_NORM_CENTER;
      lastFilteredPacketMs = pkt_ms;
      lastDerivPacketMs    = pkt_ms;
      dError_per_sec       = 0.0f;
    }

    // Advance the LPF + derivative only when a new packet has
    // arrived. Doing it every tick either filters the same value
    // into itself (no-op) or produces a near-zero dt that makes the
    // derivative explode on numerical noise.
    if (pkt_ms != 0 && pkt_ms != lastFilteredPacketMs) {
      lastFilteredPacketMs = pkt_ms;
      const float raw = (float)cx_norm;
      filt_cx = TRACK_LPF_ALPHA * raw + (1.0f - TRACK_LPF_ALPHA) * filt_cx;

      const float errorNow = filt_cx - (float)NECK_NORM_CENTER;
      if (lastDerivPacketMs != 0) {
        const uint32_t dt_pkt_ms = pkt_ms - lastDerivPacketMs;
        // Reject pathological gaps: <1 ms is numerical noise; >500 ms
        // probably means we just came out of SWEEP and the "previous"
        // error is meaningless. Leave dError_per_sec at its last
        // value in those cases.
        if (dt_pkt_ms > 0 && dt_pkt_ms < 500) {
          dError_per_sec =
              (errorNow - lastFilteredError) * 1000.0f / (float)dt_pkt_ms;
        }
      }
      lastDerivPacketMs = pkt_ms;
      lastFilteredError = errorNow;
    }

    const float error    = filt_cx - (float)NECK_NORM_CENTER;
    const float absError = error < 0.0f ? -error : error;

    if (absError > (float)TRACK_DEADBAND_NORM) {
      float rate = (float)TRACK_SIGN
                 * (TRACK_KP * error + TRACK_KD * dError_per_sec);
      if (rate >  TRACK_MAX_RATE_DPS) rate =  TRACK_MAX_RATE_DPS;
      if (rate < -TRACK_MAX_RATE_DPS) rate = -TRACK_MAX_RATE_DPS;
      neckAngle += rate * dt;
      if (rate >  0.5f) lastTrackDir = +1;
      else if (rate < -0.5f) lastTrackDir = -1;
    }

    wasTrackingLastTick = true;
  } else {
    // SWEEP. Only inherit direction from the last TRACK on the actual
    // TRACK -> SWEEP edge -- never every tick, or the bounce logic at
    // NECK_MIN/MAX gets overwritten on the very next pass and the
    // servo grinds an end stop (V1 bug fixed 2026-05-18).
    if (wasTrackingLastTick && lastTrackDir != 0) {
      sweepDir = lastTrackDir;
    }
    wasTrackingLastTick = false;

    neckAngle += (float)sweepDir * SWEEP_RATE_DPS * dt;

    if (neckAngle >= NECK_MAX) {
      neckAngle = NECK_MAX;
      sweepDir  = -1;
    } else if (neckAngle <= NECK_MIN) {
      neckAngle = NECK_MIN;
      sweepDir  = +1;
    }
  }

  if (neckAngle < NECK_MIN) neckAngle = NECK_MIN;
  if (neckAngle > NECK_MAX) neckAngle = NECK_MAX;

  // NECK_FORCE_STRAIGHT debug override: only the output is pinned. The
  // PD/SWEEP state above keeps updating, so flipping this back to false
  // and rebooting picks up a clean FSM with no stale integrator state.
  commandedNeckAngle = NECK_FORCE_STRAIGHT ? NECK_CENTER : neckAngle;
}

// Demos/actions drive the neck themselves; when they hand back, start
// the vision neck from wherever they left it (no jump).
void neckSetAngle(float angle) {
  if (angle < NECK_MIN) angle = NECK_MIN;
  if (angle > NECK_MAX) angle = NECK_MAX;
  neckAngle = angle;
  commandedNeckAngle = angle;
}

// Helper for main.ino: "do we currently have a fresh vision packet
// that freezes the neck?" Matches the haveRecentLock branch in
// neckUpdate(): status=1 during DWELL_VERIFY (cx=128) or TAG_TRACK.
bool neckHaveRecentLock(uint32_t now_ms) {
  const uint8_t  status = visionEffectiveStatus(now_ms);
  const uint32_t pkt_ms = g_vision_packet_ms;
  return (status != 0) && (pkt_ms != 0) && ((now_ms - pkt_ms) <= LOST_TIMEOUT_MS);
}

// Confirmed TAG_TRACK only: status=1 AND real centroid (cx != 128).
// DWELL_VERIFY sends status=1 with cx=128 to freeze the neck without
// steering; AUTO_FOLLOW promote/demote and ToF halt must use this
// helper so the robot does not walk toward unconfirmed blobs.
bool neckHaveConfirmedTrack(uint32_t now_ms) {
  if (!neckHaveRecentLock(now_ms)) {
    return false;
  }
  return visionEffectiveCx(now_ms) != NECK_NORM_CENTER;
}
