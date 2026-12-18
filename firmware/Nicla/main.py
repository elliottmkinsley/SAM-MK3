"""
Automoton DEMOS fork of the Nicla firmware. Identical to Automoton_V2's
Nicla/main.py except for ONE addition: the Nano can now take over the
RGB LED ("the eye") during scripted demos. See "Demo LED override"
below and Nano/nano_demo/led.ino. When no override packets arrive the
LED behaves exactly like V2 (red search / green lock / blue arrived).

Automoton Stage 1 - Nicla Vision firmware (color-blob + shape verified target).

Role: UART transmitter + four-stage detection pipeline + FSM.

Detection pipeline (each stage is a hard reject -- a false positive must
satisfy ALL four to slip through):

    Stage 1: LAB color filter   find_blobs(COLOR_THRESHOLDS)
                                catches anything magenta-ish, multiple
                                tuples cover dim-edge through saturated.
    Stage 2: size filter        pixels_threshold / area_threshold inside
                                find_blobs. Drops tiny incidental specks.
    Stage 3: geometry filter    choose_target_blob applies aspect-ratio,
                                density, and elongation gates. THIS is
                                where "magenta sweater", "pink wall
                                reflection", and "long magenta lanyard"
                                get rejected -- they pass color+size but
                                are the wrong shape for an iPad screen.
    Stage 4: scoring            pixels * density picks the cleanest
                                surviving candidate (dense + large).

State machine (consumes Stage 4 output, one best blob per frame):

    SEARCH_SWEEP -- Uno sweeps neck. Nicla runs the pipeline every
                    frame. When a survivor appears, jump to DWELL_VERIFY.
    DWELL_VERIFY -- Tell the Uno to FREEZE the neck. Confirm a blob
                    survives the pipeline for LOCK_CONFIRM_FRAMES
                    inside DWELL_VERIFY_MS.
    TAG_TRACK    -- Confirmed. Send real cx_norm so the Uno's PD
                    controller can actively keep the iPad centered.

Wire payload to the Arduino Nano (UART at UART_BAUD 8N1, 6 bytes per frame):

    byte 0: 0xAA     marker so the Nano parser can re-sync
    byte 1: status   0 = SEARCH (Uno sweeps), 1 = FREEZE (Uno holds)
    byte 2: cx_norm  blob center x mapped to 0..255 (128 = no info)
    byte 3: cy_norm  blob center y mapped to 0..255 (128 = no info)
    byte 4: size_norm  target.pixels() // 256, capped at 255. 0 = no blob.
                       Free distance proxy for the Nano-side personal-
                       bubble + distance-aware speed lerp behaviors.
    byte 5: tof_close  1 = onboard VL53L1X reports target <= TOF_HALT_MM
                       while in TAG_TRACK (vision lock). 0 otherwise.
                       Authoritative close-range stop signal for the Nano;
                       unlike size_norm this stays monotonic when the
                       iPad fills the camera FOV.

cx_norm is set to 128 (centered) during DWELL_VERIFY so the Uno's
deadband is not crossed. During TAG_TRACK we send the real centroid.
The Nano promotes AUTO_FOLLOW only when status=1 AND cx != 128
(confirmed TAG_TRACK), not during VERIFY freeze.
size_norm is sent whenever a candidate blob exists (SEARCH/VERIFY/TRACK)
so the Nano can engage its personal bubble even before VERIFY confirms.
tof_close is only ever 1 in TAG_TRACK when the ToF ranger confirms
the target is within TOF_HALT_MM (default 304 mm = 1 ft).

Wiring (Nicla bottom-edge pads -> Nano):
    Nicla SDA pad (UART4 TX) -> Nano A4 (custom UART RX)
    Nicla SCL pad (UART4 RX) <- Nano A5 (LED return channel)
    Nicla GND                -> Nano GND

Reading the diagnostic terminal output (debugging without a GUI):

    Every ~200 ms while in SEARCH the firmware prints a structured
    candidate report:

      [SEARCH_SWEEP] n=4 reject={wrong_ar:1, low_density:2, too_round:0, too_elongated:0} best={px=287 ar=1.42 density=0.81 elong=0.30} cooldown=0ms

    Interpretation:
      n=N                   -- how many blobs passed Stages 1+2 (color and size).
                               If n=0, the LAB or size threshold is too tight.
      reject={...}          -- per-stage geometry rejections. If a stage's
                               count is high and you EXPECT the iPad to be
                               in view, that stage's threshold is too tight.
                               too_round means the blob is almost perfectly
                               circular / square (elongation < min) -- usually
                               a reflection, not a real iPad rectangle.
      best={ok}             -- if a blob survived all four stages, this is
                               its shape stats. If best=NONE_after_geo, the
                               geometry filter killed every candidate; if
                               best=NONE, nothing made it past Stages 1+2.

    In TRACK you instead see:
      [TAG_TRACK] cx_n=128 cy_n=128 px=512

Calibration workflow (when ambient lighting changes a lot):

    1. Set CALIBRATION_MODE = True below.
    2. Flash. Point the camera so the white crosshair sits in the
       middle of the colored screen you intend to use as the target.
    3. Watch the serial console. Every ~400 ms it prints a line like:
           [CALIBRATE]   -> COLOR_THRESHOLDS = [(L_lo, L_hi, A_lo, A_hi, B_lo, B_hi)]
    4. Copy that line into COLOR_THRESHOLDS[0] below (widen per the
       recipe next to COLOR_THRESHOLDS). Leave tuple-2 alone.
    5. Set CALIBRATION_MODE = False and reflash.

LED behavior:
    RED           = SEARCH or DWELL_VERIFY (target not locked)
    GREEN         = TAG_TRACK, target locked but not yet at halt range
    BLUE (flash)  = TAG_TRACK + ToF <= TOF_HALT_MM ("found object,
                    arrived within 1 ft"). Robot legs freeze via
                    tof_close on the UART wire.
"""

import time
import sensor
import pyb
from machine import UART, I2C

try:
    import vl53l1x
except ImportError:
    vl53l1x = None


# --------------------------- Link configuration ---------------------------
# UART to the Nano. machine.UART(4) on the Nicla Vision maps to the
# bottom-edge SDA pad (UART4 TX) and SCL pad (UART4 RX). Reserve
# these pads for UART while running the vision and LED links.
UART_NUM        = 4
# Keep this baud rate in sync with NICLA_LINK_BAUD in vision_link.ino.
# The faster 115200 setting lost frames during battery-powered tests.
UART_BAUD       = 57600
LINK_MARKER     = 0xAA       # framing byte; Nano parser drops bytes until it sees this
ENABLE_LINK_OUTPUT = True    # set False to silence the UART for vision-only debug

# ------------------------ Onboard VL53L1X ToF ranger ----------------------
# Nicla Vision ships a ST VL53L1CB on internal I2C bus 2 (PMIC bus).
# OpenMV exposes it via the frozen `vl53l1x` driver. Used for the
# authoritative <=1 ft stop: unlike blob pixel count, ToF distance
# stays monotonic when the iPad fills the camera FOV.
#
# tof_close on the UART wire is 1 only when ALL of:
#   - FSM is in TAG_TRACK (green lock)
#   - consecutive valid ToF reads <= TOF_HALT_MM
# When tof_close is 1 the blue LED flashes ("found object, arrived").
TOF_HALT_MM              = 304    # 1 ft in mm
TOF_RELEASE_MM           = 360    # ~1.15 ft hysteresis before clearing halt
TOF_MIN_VALID_MM         = 40     # ignore closer-than-this (sensor floor noise)
TOF_MAX_VALID_MM         = 4000   # ignore farther-than-this (no target / OOR)
TOF_CLOSE_CONSECUTIVE    = 2      # frames within halt range before asserting
TOF_FOUND_FLASH_MS       = 250    # blue LED toggle period when arrived

# ---------------------------- Detection target ----------------------------
# Set True to print a recommended LAB threshold every frame instead of
# running the FSM. See the calibration workflow in the module docstring.
CALIBRATION_MODE = False

# LAB thresholds for the target color used by image.find_blobs().
# Format: (L_min, L_max, A_min, A_max, B_min, B_max). Multiple tuples
# are allowed; a pixel matching ANY of them counts, and find_blobs()
# with merge=True unions all matching pixels into a single blob.
#
# Two complementary tuples cover the realistic range of how the iPad
# actually presents to the camera:
#
#   Tuple 1 (broad magenta band): L 30..90 catches everything from
#     dim off-axis edges and vignetted corners up to nearly-saturated
#     pixels. The chroma band (A 0..127, B 0..-15) demands the blue-
#     leaning magenta signature -- this is what distinguishes the
#     iPad from red/orange/pink and is the main false-positive defense.
#
#   Tuple 2 (over-saturated center): L 70..100 catches the very
#     brightest pixels at the iPad center where the camera's sensor
#     clips toward white. The narrow chroma band still demands a
#     residual magenta tint so plain white surfaces don't trigger.
#     Without this tuple, the brightest part of the iPad's screen
#     reads as white and produces a hole in the middle of the blob,
#     splitting one big blob into two small ones that may both fall
#     below BLOB_MIN_PIXELS.
#
# Quick re-calibration if detection drops off (e.g. you changed
# lighting, swapped the iPad app, or dimmed the screen):
#   1. Set CALIBRATION_MODE = True below, reflash.
#   2. Aim the OpenMV IDE crosshair at the iPad center at your
#      target working distance. The terminal will print a tight
#      LAB tuple ~2x/sec.
#   3. Copy that tuple into the first slot below but WIDEN it
#      manually: L by +/- 25, A by +/- 15, B by +/- 15. Keep
#      tuple 2 unchanged.
#   4. Set CALIBRATION_MODE = False, reflash. Re-test at range.
COLOR_THRESHOLDS = [
    (30, 100, -128, 127, -128, -15),  # broad magenta (bench-proven 2026-06-26)
    (70, 100,  -50,  25,  -40,   0),  # saturated center; A_max=25 closes L=88-91 gap
]

# Minimum blob size for a real detection. Set to extend the useful
# range of the detector vs. the older 800-pixel value, which required
# the iPad to fill ~1% of the QVGA frame and only worked within ~1 ft.
# Empirical sizes from the 4-scenario tuning capture:
#     iPad at 2 ft (portrait):  14000-22000 px
#     iPad at 5 ft (portrait):   5000-10000 px
#     iPad at 8 ft (portrait):   2000-5000  px
#     Empty-scene false positives clustered at 500-3900 px.
# Setting BLOB_MIN_PIXELS = 2000 keeps the iPad detectable out to
# ~8 ft while killing the entire <2000 px noise floor in one move.
# This is by far the highest-leverage knob: every blob smaller than
# this never even reaches the geometry filter.
#
# Trade-offs:
#   Lower to 1500 if you need range beyond 8 ft -- some false
#     positives at 1500-2000 px will leak through and you'll need
#     to tighten Stage 3 to compensate.
#   Raise to 3000 if you only care about 0-5 ft and want to be
#     basically immune to anything past arm's length.
BLOB_MIN_PIXELS = 2000
BLOB_MIN_AREA   = 4000  # bounding-box area in pixels^2

# -------------------- Stage 3: geometry filter ---------------------------
# Values below are DATA-DERIVED from a 4-scenario tuning capture
# (empty scene, iPad at 2 ft, 5 ft, 8 ft in portrait at max brightness),
# refined a second time after the first pass let through a stubborn
# population of "near-square, mid-density" false positives during the
# empty-scene walkaround.
#
# Observed iPad shape envelope across all distances:
#   pixels        2000-22000 (drops with distance squared)
#   aspect ratio  0.71 - 1.04 (always portrait-ish; tight!)
#   density       0.65 - 0.90 (the screen is a solid color rectangle)
#   elongation    0.25 - 0.55 (rectangles have unequal eigenvalues)
#
# Observed false-positive envelope in the empty-scene capture (after
# Stage 2 size raised to 2000):
#   density       0.55 - 0.65 (sparse, scattered magenta pixels in bbox)
#   elongation    0.01 - 0.25 (near-perfect squares / glare circles)
# Tightening BLOB_DENSITY_MIN to 0.62 AND adding a NEW
# BLOB_ELONGATION_MIN of 0.25 killed every test-1 false positive while
# leaving every test-2/3/4 iPad detection intact.
#
# The LAB threshold (Stage 1) and pixel-count gate (Stage 2) only know
# COLOR and SIZE. They cannot distinguish "iPad screen" from "magenta
# sweater" or "pink wall reflection" because all three can be the right
# color and big enough. The geometry filter is the precision stage: it
# rejects anything that is the right color and big enough but the WRONG
# SHAPE for an iPad. Without this stage the system was over-detecting
# on any pinkish object in the room.
#
# Four independent shape constraints, each a hard reject:
#
#   BLOB_AR_MIN / BLOB_AR_MAX  - bounding-box width / height. iPad
#                                portrait runs 0.69-0.95 in our scans;
#                                landscape 1.33-1.45. The [0.55, 1.10]
#                                band covers portrait + a slight tilt
#                                while killing the elongated room
#                                reflections that sit at 1.15-2.5.
#                                Tighten to [0.65, 1.00] if portrait-
#                                only, widen to [0.55, 1.80] for both
#                                orientations.
#   BLOB_DENSITY_MIN           - matching pixels / bbox area. iPad's
#                                solid screen reliably scores 0.65-0.90
#                                in our scans. Wall reflections / cloth
#                                blobs cluster at 0.55-0.62 (the
#                                bounding box contains a lot of empty
#                                space between scattered magenta
#                                pixels). 0.62 is the empirical
#                                boundary between the two populations.
#   BLOB_ELONGATION_MIN        - 1 - eigenval_min/eigenval_max.
#                                Lower bound: real iPad screens are
#                                rectangles, so eigenvalues differ;
#                                elongation is reliably >=0.25 in
#                                portrait. False positives from
#                                near-symmetric reflections produce
#                                "too perfect" circular/square blobs
#                                with elongation 0.01-0.22. This was
#                                the single largest false-positive
#                                signal in our test-1 empty-scene
#                                walkaround.
#   BLOB_ELONGATION_MAX        - upper bound: long thin streaks
#                                (lanyards, edge bleed) score 0.85+
#                                and get rejected.
#
# All four are easy to override per the tuning table at the bottom
# of this comment block:
#
#   False-positive on rectangular junk    -> tighten BLOB_AR range
#   False-positive on near-circular blobs -> raise BLOB_ELONGATION_MIN
#                                            (e.g. 0.30)
#   False-positive on partial-fill blobs  -> raise BLOB_DENSITY_MIN
#                                            (e.g. 0.70)
#   iPad in portrait being rejected       -> lower BLOB_AR_MIN to 0.50
#   iPad straight-on being rejected       -> lower BLOB_ELONGATION_MIN
#                                            (e.g. 0.15)
#   iPad off-axis being rejected          -> lower BLOB_DENSITY_MIN
#                                            (e.g. 0.55)
#   Long iPad bezel being rejected        -> raise BLOB_ELONGATION_MAX
#
# To disable geometry filtering entirely (color-only fallback):
#   BLOB_AR_MIN = 0.0, BLOB_AR_MAX = 99.0,
#   BLOB_DENSITY_MIN = 0.0,
#   BLOB_ELONGATION_MIN = 0.0, BLOB_ELONGATION_MAX = 1.0.
BLOB_AR_MIN          = 0.55
BLOB_AR_MAX          = 1.55   # portrait + landscape iPad
BLOB_DENSITY_MIN     = 0.62
BLOB_ELONGATION_MIN  = 0.25
BLOB_ELONGATION_MAX  = 0.70
BLOB_DENSITY_MIN_HOLD  = 0.58  # TRACK-only: survive one sparse frame
CENTROID_TIE_SCORE_FRAC = 0.15

# ---------------------- Tuning instrumentation ----------------------------
# One-shot data collection mode for dialing in the geometry constants
# from real scene data instead of guessing. When True:
#   - find_blobs's size gate is lowered to TUNING_MIN_PIXELS so even
#     small/far blobs show up in the data (otherwise the iPad at 8 ft
#     gets filtered out before we can see it)
#   - Every frame prints one line per surviving blob with all four
#     shape stats and which (if any) geometry stage rejected it:
#       [TUNE] b0 px=287 ar=0.71 d=0.83 e=0.31 OK
#       [TUNE] b1 px=120 ar=2.40 d=0.45 e=0.68 REJ(ar)
#       [TUNE] b2 px=860 ar=1.05 d=0.63 e=0.12 REJ(round)
#       [TUNE] b3 px=540 ar=0.92 d=0.55 e=0.40 REJ(density)
#   - The FSM is bypassed entirely while tuning; the head will sit
#     parked. Color LED still updates so you can see whether a frame
#     thinks it sees a target.
#
# Workflow:
#   1. Set TUNING_VERBOSE = True, reflash.
#   2. Compare the target at several distances and angles with an empty scene.
#   3. Inspect [TUNE] rejection reasons and adjust thresholds as needed.
#   4. Set TUNING_VERBOSE = False and reflash.
TUNING_VERBOSE      = False    # off in normal operation; flip True to recollect
TUNING_MIN_PIXELS   = 50       # only used when TUNING_VERBOSE = True
TUNING_MIN_AREA     = 100      # only used when TUNING_VERBOSE = True
TUNING_MAX_REPORTED = 6        # cap blobs printed per frame to avoid terminal flood

# Structured bench capture: prints timed scenario prompts on serial so
# CALIBRATION_MODE / TUNING_VERBOSE sessions follow the same script.
# Enable this on the Nicla to inspect the capture in the OpenMV terminal.
CAPTURE_SCRIPT_MODE = False
CAPTURE_SCENARIO_DWELL_MS = 12000   # pause between scripted prompts

# ----------------------------- Camera profile -----------------------------
# RGB565 is required for LAB-based find_blobs(). QVGA gives us much
# more headroom than QQVGA so the colored screen is detected from
# farther away. Drop to sensor.QQVGA if FPS suffers.
PIXFORMAT = sensor.RGB565
FRAMESIZE = sensor.QVGA

# Let auto-exposure / auto-whitebal settle on the scene, then LOCK so
# the LAB readings stay stable.
CAMERA_AUTO_WARMUP_MS = 2000
# Scene AE re-warmup disabled: pointing at the bright iPad spiked L_mean
# and constantly reset exposure, which broke color detection entirely.
ENABLE_SCENE_REWARMUP = False
SCENE_L_DRIFT_DELTA = 18
SCENE_L_DRIFT_SUSTAIN_MS = 3000
CAMERA_REWARMUP_MS = 500

# ---------------------- State-machine tunables ----------------------------
# Simple VERIFY (bench-proven): 3 blob frames within 600 ms -> TRACK.
# Nano only walks on confirmed TAG_TRACK (cx!=128), so VERIFY can stay
# lightweight without causing phantom walks.
LOCK_CONFIRM_FRAMES = 3
DWELL_VERIFY_MS = 600
VERIFY_FAIL_COOLDOWN_MS = 1500
# TRACK -> SEARCH if blob missing this long. MUST stay in lockstep with
# the Uno's LOST_TIMEOUT_MS in Uno/main/main.ino -- whichever side times
# out first wins, so a mismatch means one side starts sweeping while the
# other is still in TRACK. Raised from 800 to 1200 to bridge single bad
# frames caused by gait-induced motion blur while the body is walking.
TAG_LOST_TIMEOUT_MS = 1200

# Loop pacing. Reverted to 15 ms after a snappiness experiment at 5 ms
# coincided with the camera no longer reliably detecting the iPad in
# the field. The mechanism is unproven (LOOP_SLEEP_MS should only
# change loop FREQUENCY, not find_blobs's per-frame result), but the
# correlation was strong enough that 15 ms is the safe value. The
# camera frame period (~33 ms at QVGA/30 fps) is the real ceiling on
# how fast the FSM can produce updates anyway, so 15 ms vs 5 ms only
# changes latency by ~10 ms / frame. If you want to retry 5 ms later,
# re-test detection at the same distance/lighting first.
LOOP_SLEEP_MS = 15

NOT_VISIBLE_CENTER_BYTE = 128

# Calibration print rate (ms).
CALIBRATION_PRINT_PERIOD_MS = 400

# State constants.
STATE_SEARCH = 0
STATE_VERIFY = 1
STATE_TRACK  = 2

STATE_NAMES = {
    STATE_SEARCH: "SEARCH_SWEEP",
    STATE_VERIFY: "DWELL_VERIFY",
    STATE_TRACK:  "TAG_TRACK",
}

# Runtime camera details (filled in init_camera()).
ACTIVE_FRAMESIZE_NAME = "UNKNOWN"
ACTIVE_FRAMESIZE_PIXELS = (0, 0)


# ----------------------- Camera + detection helpers -----------------------

def init_camera():
    global ACTIVE_FRAMESIZE_NAME, ACTIVE_FRAMESIZE_PIXELS

    sensor.reset()
    sensor.set_pixformat(PIXFORMAT)
    sensor.set_framesize(FRAMESIZE)

    # Warm up with auto-exposure + auto-whitebal ON so the camera adapts
    # to the bright iPad screen rather than crushing it to white.
    try:
        sensor.set_auto_gain(True)
    except Exception as e:
        print("INFO: set_auto_gain(True) not applied:", e)
    try:
        sensor.set_auto_whitebal(True)
    except Exception as e:
        print("INFO: set_auto_whitebal(True) not applied:", e)

    sensor.skip_frames(time=CAMERA_AUTO_WARMUP_MS)

    # Lock the controls so calibrated LAB thresholds stay valid.
    try:
        sensor.set_auto_gain(False)
    except Exception as e:
        print("INFO: set_auto_gain(False) not applied:", e)
    try:
        sensor.set_auto_whitebal(False)
    except Exception as e:
        print("INFO: set_auto_whitebal(False) not applied:", e)

    sensor.skip_frames(time=300)

    ACTIVE_FRAMESIZE_NAME = "RGB565/QVGA"
    ACTIVE_FRAMESIZE_PIXELS = (sensor.width(), sensor.height())


def camera_rewarmup_lock():
    """Short AE/WB on -> re-lock. Used when scene brightness drifts."""
    try:
        sensor.set_auto_gain(True)
    except Exception:
        pass
    try:
        sensor.set_auto_whitebal(True)
    except Exception:
        pass
    sensor.skip_frames(time=CAMERA_REWARMUP_MS)
    try:
        sensor.set_auto_gain(False)
    except Exception:
        pass
    try:
        sensor.set_auto_whitebal(False)
    except Exception:
        pass
    sensor.skip_frames(time=200)


def sample_scene_l_mean(img):
    try:
        return float(img.get_statistics().l_mean())
    except Exception:
        return None


def choose_target_blob(blobs, density_min=None, prev_cx=None, prev_cy=None,
                       prefer_centroid=False):
    """
    Apply the geometry filter on top of the color-and-size filtered blobs
    returned by find_blobs() and pick the best surviving candidate.

    When prefer_centroid is True and two blobs score within
    CENTROID_TIE_SCORE_FRAC, the one nearer (prev_cx, prev_cy) wins.

    Returns (best_blob_or_None, diag_dict).
    """
    if density_min is None:
        density_min = BLOB_DENSITY_MIN

    diag = _empty_candidate_diag()
    if not blobs:
        return None, diag

    try:
        diag["n_blobs"] = len(blobs)
    except Exception:
        return None, diag

    survivors = []
    for b in blobs:
        try:
            pixels = b.pixels()
            w = b.w()
            h = b.h()
            density = b.density()
            elongation = b.elongation()
        except Exception:
            continue

        if h <= 0:
            continue
        ar = float(w) / float(h)

        if ar < BLOB_AR_MIN or ar > BLOB_AR_MAX:
            diag["wrong_ar"] += 1
            continue
        if density < density_min:
            diag["low_density"] += 1
            continue
        if elongation < BLOB_ELONGATION_MIN:
            diag["too_round"] += 1
            continue
        if elongation > BLOB_ELONGATION_MAX:
            diag["too_elongated"] += 1
            continue

        score = float(pixels) * float(density)
        survivors.append((score, b, pixels, ar, density, elongation))

    if not survivors:
        return None, diag

    survivors.sort(key=lambda t: -t[0])
    best_score, best, best_pixels, best_ar, best_density, best_elongation = survivors[0]

    if prefer_centroid and prev_cx is not None and prev_cy is not None and len(survivors) > 1:
        second_score = survivors[1][0]
        if second_score >= best_score * (1.0 - CENTROID_TIE_SCORE_FRAC):
            def _centroid_dist(entry):
                try:
                    bx = entry[1].cx()
                    by = entry[1].cy()
                except Exception:
                    return 999999
                dx = bx - prev_cx
                dy = by - prev_cy
                return dx * dx + dy * dy
            best_entry = min(survivors[:2], key=_centroid_dist)
            best_score, best, best_pixels, best_ar, best_density, best_elongation = best_entry

    diag["best_pixels"]     = best_pixels
    diag["best_ar"]         = best_ar
    diag["best_density"]    = best_density
    diag["best_elongation"] = best_elongation

    return best, diag


def _verify_reset_state():
    return {
        "hit_ring": [],
        "cx_samples": [],
        "cy_samples": [],
        "density_samples": [],
        "elong_samples": [],
        "tof_samples": [],
        "last_cx_norm": NOT_VISIBLE_CENTER_BYTE,
        "last_cy_norm": NOT_VISIBLE_CENTER_BYTE,
    }


def _verify_record_frame(vstate, target, img, tof_mm):
    if target is not None:
        vstate["hit_ring"].append(1)
        try:
            bx = target.cx()
            by = target.cy()
            cx_n = norm_byte(bx, img.width())
            cy_n = norm_byte(by, img.height())
            density = target.density()
            elong = target.elongation()
        except Exception:
            vstate["hit_ring"][-1] = 0
            return
        vstate["cx_samples"].append(cx_n)
        vstate["cy_samples"].append(cy_n)
        vstate["density_samples"].append(float(density))
        vstate["elong_samples"].append(float(elong))
        vstate["last_cx_norm"] = cx_n
        vstate["last_cy_norm"] = cy_n
    else:
        vstate["hit_ring"].append(0)

    if tof_mm is not None:
        vstate["tof_samples"].append(int(tof_mm))
        while len(vstate["tof_samples"]) > VERIFY_WINDOW_SIZE:
            vstate["tof_samples"].pop(0)

    while len(vstate["hit_ring"]) > VERIFY_WINDOW_SIZE:
        vstate["hit_ring"].pop(0)


def _verify_centroid_stable(vstate):
    cx_s = vstate["cx_samples"]
    cy_s = vstate["cy_samples"]
    if len(cx_s) < 2:
        return True
    for i in range(1, len(cx_s)):
        if abs(cx_s[i] - cx_s[i - 1]) > VERIFY_CENTROID_MAX_JUMP:
            return False
        if abs(cy_s[i] - cy_s[i - 1]) > VERIFY_CENTROID_MAX_JUMP:
            return False
    return True


def _verify_shape_stable(vstate):
    d = vstate["density_samples"]
    e = vstate["elong_samples"]
    if len(d) < 2:
        return True
    if (max(d) - min(d)) > VERIFY_DENSITY_MAX_VAR:
        return False
    if (max(e) - min(e)) > VERIFY_ELONG_MAX_VAR:
        return False
    return True


def _verify_tof_supports_lock(vstate, tof_mm):
    """True when ToF reads a plausible walk-range target during VERIFY."""
    samples = vstate.get("tof_samples", [])
    if tof_mm is not None:
        check = [tof_mm]
    elif samples:
        check = [samples[-1]]
    else:
        return False
    for mm in check:
        if mm < TOF_VERIFY_SUPPORT_MIN_MM or mm > TOF_VERIFY_SUPPORT_MAX_MM:
            return False
    if len(samples) >= 2:
        recent = samples[-3:]
        spread = max(recent) - min(recent)
        if spread > int(max(recent) * 0.25):
            return False
    return True


def _verify_tof_rejects(target, tof_mm):
    """True if ToF says this blob is implausible (large but far away)."""
    if target is None or tof_mm is None:
        return False
    try:
        size_norm = min(255, target.pixels() // 256)
    except Exception:
        return False
    if size_norm < TOF_VERIFY_SIZE_NORM_MIN:
        return False
    return tof_mm > TOF_VERIFY_REJECT_MM


def _verify_score_ok(target, vstate):
    if target is not None:
        try:
            return float(target.pixels()) * float(target.density()) >= VERIFY_SCORE_FLOOR
        except Exception:
            return False
    # Blob flickered off this frame but window had recent good hits.
    d = vstate["density_samples"]
    if not d:
        return False
    return d[-1] >= (BLOB_DENSITY_MIN * 0.95)


def _verify_ready_to_track(vstate, verify_started_ms, now_ms, target,
                           last_blob_seen_ms, tof_mm):
    if time.ticks_diff(now_ms, verify_started_ms) < DWELL_VERIFY_MS:
        return False, "dwell"
    ring = vstate["hit_ring"]
    if len(ring) < VERIFY_WINDOW_SIZE:
        return False, "window"
    tof_ok = _verify_tof_supports_lock(vstate, tof_mm)
    min_hits = VERIFY_MIN_HITS - 1 if tof_ok else VERIFY_MIN_HITS
    if sum(ring[-VERIFY_WINDOW_SIZE:]) < min_hits:
        return False, "hits"
    if target is None:
        if (last_blob_seen_ms == 0
                or time.ticks_diff(now_ms, last_blob_seen_ms) > VERIFY_MISS_GRACE_MS):
            return False, "miss"
    if not _verify_centroid_stable(vstate):
        if not tof_ok:
            return False, "centroid"
    if not _verify_shape_stable(vstate):
        if not tof_ok:
            return False, "shape"
    if not _verify_score_ok(target, vstate):
        return False, "score"
    return True, "ok"


CAPTURE_SCENARIOS = [
    "CALIB dim room iPad center 2ft",
    "CALIB dim room iPad center 5ft",
    "CALIB dim room iPad center 8ft",
    "CALIB bright room iPad center 2ft",
    "CALIB bright room iPad center 5ft",
    "CALIB bright room iPad center 8ft",
    "CALIB bright room iPad off-axis 30deg",
    "CALIB bright room iPad off-axis 45deg",
    "TUNE empty room walkaround NO iPad",
    "TUNE iPad bright 2ft portrait",
    "TUNE iPad bright 5ft portrait",
    "TUNE iPad bright 8ft portrait",
    "TUNE iPad dim 2ft portrait",
    "TUNE iPad dim 5ft portrait",
    "TUNE iPad dim 8ft portrait",
]


def capture_script_tick(now_ms, last_prompt_ms, scenario_idx):
    """Print the next bench scenario prompt when dwell elapses."""
    if not CAPTURE_SCENARIOS:
        return last_prompt_ms, scenario_idx
    if last_prompt_ms == 0 or time.ticks_diff(now_ms, last_prompt_ms) >= CAPTURE_SCENARIO_DWELL_MS:
        label = CAPTURE_SCENARIOS[scenario_idx % len(CAPTURE_SCENARIOS)]
        mode_hint = "Set CALIBRATION_MODE=True" if label.startswith("CALIB") else "Set TUNING_VERBOSE=True"
        print("")
        print("[CAPTURE] === Scenario %d/%d: %s ==="
              % (scenario_idx + 1, len(CAPTURE_SCENARIOS), label))
        print("[CAPTURE] %s before this scenario if not already active." % mode_hint)
        print("[CAPTURE] Hold setup steady for %ds, then copy serial output."
              % (CAPTURE_SCENARIO_DWELL_MS // 1000))
        print("")
        return now_ms, scenario_idx + 1
    return last_prompt_ms, scenario_idx


def _empty_candidate_diag():
    return {
        "n_blobs":         0,
        "wrong_ar":        0,
        "low_density":     0,
        "too_round":       0,
        "too_elongated":   0,
        "best_pixels":     0,
        "best_ar":         0.0,
        "best_density":    0.0,
        "best_elongation": 0.0,
    }


def norm_byte(value, span):
    if span <= 1:
        return NOT_VISIBLE_CENTER_BYTE
    n = (int(value) * 255) // (span - 1)
    if n < 0:
        return 0
    if n > 255:
        return 255
    return n


def calibration_step(img):
    """
    Sample the small patch in the center of the frame and print a
    ready-to-paste COLOR_THRESHOLDS tuple. Also draws the sampled
    rectangle + crosshair so it's easy to aim in the OpenMV preview.
    """
    w = img.width()
    h = img.height()
    patch_w = max(10, w // 10)
    patch_h = max(10, h // 10)
    x0 = (w - patch_w) // 2
    y0 = (h - patch_h) // 2

    stats = img.get_statistics(roi=(x0, y0, patch_w, patch_h))
    L  = stats.l_mean();  A  = stats.a_mean();  B  = stats.b_mean()
    Ls = stats.l_stdev(); As = stats.a_stdev(); Bs = stats.b_stdev()

    # Pad +/- 4 sigma (with a floor) around the mean to absorb noise
    # and slight lighting variation.
    pad_L = max(12, int(Ls * 4))
    pad_A = max(15, int(As * 4))
    pad_B = max(15, int(Bs * 4))

    L_lo = max(   0, int(L - pad_L)); L_hi = min(100, int(L + pad_L))
    A_lo = max(-128, int(A - pad_A)); A_hi = min(127, int(A + pad_A))
    B_lo = max(-128, int(B - pad_B)); B_hi = min(127, int(B + pad_B))

    img.draw_rectangle((x0, y0, patch_w, patch_h), color=(255, 255, 255))
    img.draw_cross(w // 2, h // 2, color=(255, 255, 255))

    print("[CALIBRATE] center LAB mean=(%.1f, %.1f, %.1f) stdev=(%.1f, %.1f, %.1f)"
          % (L, A, B, Ls, As, Bs))
    print("[CALIBRATE]   -> COLOR_THRESHOLDS = [(%d, %d, %d, %d, %d, %d)]"
          % (L_lo, L_hi, A_lo, A_hi, B_lo, B_hi))


# ------------------------------ UART link ---------------------------------

def init_uart():
    """
    Bring up the Nicla -> Nano UART link on UART4. We only transmit;
    the Nano parses bytes one at a time and re-syncs on the LINK_MARKER,
    so no handshake is needed. Uses the documented machine.UART API
    (which on the Nicla Vision routes UART4 TX to the SDA pad).
    """
    return UART(UART_NUM, baudrate=UART_BAUD, bits=8, parity=None, stop=1)


def init_tof():
    """
    Bring up the onboard VL53L1X on I2C(2). Returns (tof_object, log_str).
    On failure returns (None, reason) so the color pipeline keeps running
    with size_norm-only close detection as a fallback.
    """
    if vl53l1x is None:
        return None, "vl53l1x module not available in firmware"
    try:
        bus = I2C(2)
        tof = vl53l1x.VL53L1X(bus)
        # Sanity read; invalid reads return 0 or huge values and are
        # filtered downstream by read_tof_mm().
        _ = tof.read()
        return tof, "VL53L1X on I2C(2) OK"
    except Exception as e:
        return None, str(e)


def read_tof_mm(tof):
    """
    Read ToF distance in mm. Returns None if the sensor is missing or
    the reading is outside TOF_MIN_VALID_MM..TOF_MAX_VALID_MM.
    """
    if tof is None:
        return None
    try:
        mm = int(tof.read())
    except Exception:
        return None
    if mm < TOF_MIN_VALID_MM or mm > TOF_MAX_VALID_MM:
        return None
    return mm


# ------------------------- Corrupted-frame filter -------------------------
# This Nicla's camera drops/gains a byte in the pixel stream ~1-3 times a
# second (measured 2026-12-09 with camera_glitch_test.py: same rate with
# preview on/off, with/without detection load, at QVGA and QQVGA -- so it
# is the board/camera, not this script). Everything after the slip turns
# into rainbow static that is FULL of magenta, i.e. fake iPad candidates.
#
# Detector: static changes colour on every pixel; real scenes (including
# a smooth magenta iPad) don't. We sample pixel pairs along GLITCH_ROWS
# rows and measure mean |RGB difference| between neighbours.
# Calibrated on the recorded glitches: clean rows <= ~35, corrupted
# rows >= ~48, a big magenta screen ~14.
# A corrupted frame is skipped entirely: the FSM doesn't see it and the
# Nano gets the previous packet again, so nothing downstream changes.
FRAME_GLITCH_FILTER  = True
GLITCH_ROWS          = 12
GLITCH_X_STRIDE      = 8
GLITCH_JITTER_LIMIT  = 42
GLITCH_MIN_ROWS      = 2     # rows over the limit needed to reject a frame


def frame_glitched(img):
    w = img.width()
    h = img.height()
    hot = 0
    for k in range(GLITCH_ROWS):
        y = k * h // GLITCH_ROWS + h // (2 * GLITCH_ROWS)
        tot = 0
        n = 0
        for x in range(4, w - 5, GLITCH_X_STRIDE):
            p = img.get_pixel(x, y)
            q = img.get_pixel(x + 1, y)
            tot += abs(p[0] - q[0]) + abs(p[1] - q[1]) + abs(p[2] - q[2])
            n += 1
        if n and tot > GLITCH_JITTER_LIMIT * n:
            hot += 1
            if hot >= GLITCH_MIN_ROWS:
                return True
    return False


# --------------------------- Demo LED override ---------------------------
# The Nano streams [0xC5, scene, scene ^ 0xFF] every ~100 ms on the
# Nano A5 -> Nicla SCL pad (UART4 RX) wire while a demo runs. Scene
# numbers and patterns mirror Nano/nano_demo/led.ino exactly.
LED_LINK_MARKER       = 0xC5
LED_OVERRIDE_TIMEOUT_MS = 600


class LedOverride:
    def __init__(self):
        self.scene = None
        self.last_ms = 0
        self._state = 0      # 0 = wait marker, 1 = scene, 2 = check
        self._scene_byte = 0

    def feed(self, data, now_ms):
        for b in data:
            if self._state == 0:
                if b == LED_LINK_MARKER:
                    self._state = 1
            elif self._state == 1:
                self._scene_byte = b
                self._state = 2
            else:
                if b == (self._scene_byte ^ 0xFF):
                    self.scene = self._scene_byte
                    self.last_ms = now_ms
                self._state = 0

    def active(self, now_ms):
        return (self.scene is not None and self.scene != 255
                and time.ticks_diff(now_ms, self.last_ms) < LED_OVERRIDE_TIMEOUT_MS)


def led_scene_pattern(scene, now_ms):
    """Return (r, g, b) booleans. Mirror of ledPattern() in led.ino."""
    if scene == 1:
        return True, False, False
    if scene == 2:
        return False, True, False
    if scene == 3:
        return False, False, True
    if scene == 4:   # red scan blink
        return (now_ms % 500) < 420, False, False
    if scene == 5:   # blue flash
        return False, False, ((now_ms // 250) % 2) == 0
    if scene == 6:
        return True, False, True
    if scene == 7:
        return False, True, True
    if scene == 8:
        return True, True, False
    if scene == 9:
        return True, True, True
    if scene == 10:  # rainbow
        k = (now_ms // 150) % 6
        return (k in (0, 1, 5)), (k in (1, 2, 3)), (k in (3, 4, 5))
    if scene == 11:  # lock flicker red/green
        red = ((now_ms // 90) % 2) == 0
        return red, not red, False
    return False, False, False


# ----------------------------- Main loop ----------------------------------

def main():
    init_camera()

    print("")
    print("=== Nicla Stage 1: COLOR-BLOB FSM + ToF close-stop ===")
    print("Link to Nano: UART%d @ %d baud, marker=0x%02X (6-byte frames)"
          % (UART_NUM, UART_BAUD, LINK_MARKER))
    print("ToF halt: <= %d mm (%.1f ft), release > %d mm"
          % (TOF_HALT_MM, TOF_HALT_MM / 304.8, TOF_RELEASE_MM))
    print("Calibration mode:", CALIBRATION_MODE)
    print("Pixformat: RGB565")
    print("Framesize:", ACTIVE_FRAMESIZE_NAME,
          "->", ACTIVE_FRAMESIZE_PIXELS[0], "x", ACTIVE_FRAMESIZE_PIXELS[1])
    print("Color thresholds:", COLOR_THRESHOLDS)
    print("Blob min pixels / area:", BLOB_MIN_PIXELS, "/", BLOB_MIN_AREA)
    print("Dwell verify ms:", DWELL_VERIFY_MS, "confirm frames:", LOCK_CONFIRM_FRAMES)
    print("Scene re-warmup:", ENABLE_SCENE_REWARMUP)
    print("UART output enabled:", ENABLE_LINK_OUTPUT)
    if CALIBRATION_MODE:
        print("")
        print("*** CALIBRATION MODE: FSM disabled. Aim the white crosshair at ***")
        print("*** the target color and copy the printed COLOR_THRESHOLDS line. ***")
        print("")

    red_led = pyb.LED(1)
    green_led = pyb.LED(2)
    blue_led = pyb.LED(3)
    red_led.on()
    green_led.off()
    blue_led.off()

    tof, tof_log = init_tof()
    print("ToF init:", tof_log)

    uart = None
    if ENABLE_LINK_OUTPUT:
        try:
            uart = init_uart()
            print("UART link ready (UART4 TX out of SDA pad -> Nano A4).")
        except Exception as e:
            print("ERROR: UART init failed, running vision-only:", e)
            uart = None
    else:
        print("INFO: Vision-only mode active. No UART packets will be sent.")

    # FSM state.
    state = STATE_SEARCH
    verify_started_ms = 0
    verify_hit_count = 0
    verify_state = _verify_reset_state()
    last_blob_seen_ms = 0
    cooldown_until_ms = 0
    last_cx_norm = NOT_VISIBLE_CENTER_BYTE
    last_cy_norm = NOT_VISIBLE_CENTER_BYTE
    last_debug_ms = 0
    last_calibration_print_ms = 0
    tof_close_count = 0
    tof_arrived = False
    last_tof_mm = None
    boot_l_mean = None
    l_drift_since_ms = 0
    capture_last_prompt_ms = 0
    capture_scenario_idx = 0
    track_prev_cx = None
    track_prev_cy = None
    led_override = LedOverride()
    last_packet = None
    glitch_count = 0
    glitch_report_ms = 0

    while True:
        now_ms = time.ticks_ms()
        # Demo LED override packets from the Nano (UART4 RX, SCL pad).
        if uart is not None:
            try:
                n = uart.any()
                if n:
                    led_override.feed(uart.read(n), now_ms)
            except Exception:
                pass
        tof_mm = read_tof_mm(tof)
        if tof_mm is not None:
            last_tof_mm = tof_mm
        # Defensive: a transient camera hiccup used to crash the FSM,
        # which forced a reboot and dropped the UART link mid-debug.
        # Log and retry on the next pass instead.
        try:
            img = sensor.snapshot()
        except Exception as e:
            print("snapshot() failed, retrying next loop:", e)
            time.sleep_ms(LOOP_SLEEP_MS)
            continue

        # ---------- Corrupted-frame filter (see frame_glitched) --------
        if FRAME_GLITCH_FILTER and not CALIBRATION_MODE and frame_glitched(img):
            glitch_count += 1
            if ENABLE_LINK_OUTPUT and uart is not None and last_packet is not None:
                try:
                    uart.write(last_packet)   # keep the Nano's link fresh
                except Exception:
                    pass
            if time.ticks_diff(now_ms, glitch_report_ms) >= 2000:
                glitch_report_ms = now_ms
                print("[GLITCH] corrupted camera frame skipped (total %d)" % glitch_count)
            time.sleep_ms(LOOP_SLEEP_MS)
            continue

        # ---------- Bench capture script prompts ----------------------
        if CAPTURE_SCRIPT_MODE:
            capture_last_prompt_ms, capture_scenario_idx = capture_script_tick(
                now_ms, capture_last_prompt_ms, capture_scenario_idx)

        # ---------- Scene brightness drift -> AE re-warmup ------------
        if boot_l_mean is None:
            boot_l_mean = sample_scene_l_mean(img)

        if ENABLE_SCENE_REWARMUP and state == STATE_SEARCH and boot_l_mean is not None and not TUNING_VERBOSE:
            l_now = sample_scene_l_mean(img)
            if l_now is not None:
                if abs(l_now - boot_l_mean) > SCENE_L_DRIFT_DELTA:
                    if l_drift_since_ms == 0:
                        l_drift_since_ms = now_ms
                    elif time.ticks_diff(now_ms, l_drift_since_ms) >= SCENE_L_DRIFT_SUSTAIN_MS:
                        print("[CAMERA] L_mean drift %.1f -> %.1f; re-warming AE/WB"
                              % (boot_l_mean, l_now))
                        camera_rewarmup_lock()
                        try:
                            boot_l_mean = sample_scene_l_mean(sensor.snapshot())
                        except Exception:
                            boot_l_mean = l_now
                        l_drift_since_ms = 0
                        verify_state = _verify_reset_state()
                        cooldown_until_ms = time.ticks_add(now_ms, VERIFY_FAIL_COOLDOWN_MS)
                else:
                    l_drift_since_ms = 0

        # ---------- Calibration short-circuit -------------------------
        if CALIBRATION_MODE:
            if time.ticks_diff(now_ms, last_calibration_print_ms) >= CALIBRATION_PRINT_PERIOD_MS:
                last_calibration_print_ms = now_ms
                try:
                    calibration_step(img)
                except Exception as e:
                    print("CALIBRATE error:", e)
            red_led.on()
            green_led.off()
            blue_led.off()
            time.sleep_ms(LOOP_SLEEP_MS)
            continue

        # ---------------- Detection (every frame) ---------------------
        # Four-stage pipeline:
        #   Stage 1 (LAB color)     : find_blobs(COLOR_THRESHOLDS)
        #   Stage 2 (size)          : pixels_threshold / area_threshold
        #   Stage 3 (geometry)      : choose_target_blob's AR/density/elongation filter
        #   Stage 4 (scoring)       : pick best surviving by pixels*density
        # cand_diag carries per-frame rejection counts and the chosen
        # blob's shape stats, used by the debug print below.
        if TUNING_VERBOSE:
            _px_thresh = TUNING_MIN_PIXELS
            _area_thresh = TUNING_MIN_AREA
        else:
            _px_thresh = BLOB_MIN_PIXELS
            _area_thresh = BLOB_MIN_AREA

        blobs_seen = img.find_blobs(
            COLOR_THRESHOLDS,
            pixels_threshold=_px_thresh,
            area_threshold=_area_thresh,
            merge=True,
        )
        if state == STATE_TRACK:
            target, cand_diag = choose_target_blob(
                blobs_seen,
                density_min=BLOB_DENSITY_MIN_HOLD,
                prev_cx=track_prev_cx,
                prev_cy=track_prev_cy,
                prefer_centroid=True,
            )
        else:
            target, cand_diag = choose_target_blob(blobs_seen)

        # ----- Per-blob verbose tuning print (only when TUNING_VERBOSE) -----
        # Prints all stats for every surviving color blob plus which (if
        # any) geometry stage rejected it. Sorted by pixel count so the
        # biggest (most-likely-iPad) blob is always b0.
        if TUNING_VERBOSE and blobs_seen:
            scored = []
            for _b in blobs_seen:
                try:
                    _p = _b.pixels()
                except Exception:
                    continue
                scored.append((_p, _b))
            scored.sort(key=lambda t: -t[0])
            for _i, (_p, _b) in enumerate(scored[:TUNING_MAX_REPORTED]):
                try:
                    _w = _b.w(); _h = _b.h()
                    _d = _b.density(); _e = _b.elongation()
                except Exception:
                    continue
                _ar = (float(_w) / float(_h)) if _h > 0 else 0.0
                # Walk the same geometry gates choose_target_blob uses,
                # report the first one that rejects (or OK if none do).
                if _ar < BLOB_AR_MIN or _ar > BLOB_AR_MAX:
                    _verdict = "REJ(ar)"
                elif _d < BLOB_DENSITY_MIN:
                    _verdict = "REJ(density)"
                elif _e < BLOB_ELONGATION_MIN:
                    _verdict = "REJ(round)"
                elif _e > BLOB_ELONGATION_MAX:
                    _verdict = "REJ(elong)"
                elif _p < BLOB_MIN_PIXELS:
                    _verdict = "REJ(size)"
                else:
                    _verdict = "OK"
                print("[TUNE] b%d px=%d ar=%.2f d=%.2f e=%.2f %s"
                      % (_i, _p, _ar, _d, _e, _verdict))

        # ----------------------- State transitions --------------------
        if state == STATE_SEARCH:
            past_cooldown = time.ticks_diff(now_ms, cooldown_until_ms) >= 0
            if past_cooldown and target is not None:
                state = STATE_VERIFY
                verify_started_ms = now_ms
                verify_hit_count = 0
                last_blob_seen_ms = 0

        elif state == STATE_VERIFY:
            if target is not None:
                verify_hit_count += 1
                last_blob_seen_ms = now_ms
                if verify_hit_count >= LOCK_CONFIRM_FRAMES:
                    state = STATE_TRACK
                    try:
                        track_prev_cx = target.cx()
                        track_prev_cy = target.cy()
                    except Exception:
                        track_prev_cx = None
                        track_prev_cy = None
            if state == STATE_VERIFY:
                if time.ticks_diff(now_ms, verify_started_ms) >= DWELL_VERIFY_MS:
                    state = STATE_SEARCH
                    cooldown_until_ms = time.ticks_add(now_ms, VERIFY_FAIL_COOLDOWN_MS)
                    last_cx_norm = NOT_VISIBLE_CENTER_BYTE
                    last_cy_norm = NOT_VISIBLE_CENTER_BYTE

        elif state == STATE_TRACK:
            if target is not None:
                last_blob_seen_ms = now_ms
                try:
                    track_prev_cx = target.cx()
                    track_prev_cy = target.cy()
                except Exception:
                    pass
            elif time.ticks_diff(now_ms, last_blob_seen_ms) > TAG_LOST_TIMEOUT_MS:
                state = STATE_SEARCH
                track_prev_cx = None
                track_prev_cy = None
                last_cx_norm = NOT_VISIBLE_CENTER_BYTE
                last_cy_norm = NOT_VISIBLE_CENTER_BYTE

        # ---------------- ToF close-stop (TRACK only) -----------------
        # Authoritative <=1 ft halt. Only evaluated while locked so a
        # random close object during SEARCH doesn't flash blue or stop
        # the robot before vision confirms the iPad.
        if state == STATE_TRACK and tof_mm is not None:
            if tof_mm <= TOF_HALT_MM:
                tof_close_count += 1
            elif tof_mm >= TOF_RELEASE_MM:
                tof_close_count = 0
                tof_arrived = False
            # Hysteresis band (TOF_HALT_MM .. TOF_RELEASE_MM): hold
            # previous arrived state; don't increment or clear.
        elif state != STATE_TRACK:
            tof_close_count = 0
            tof_arrived = False
        # TRACK + tof_mm is None: hold tof_arrived if already latched
        # so one bad sensor frame doesn't unfreeze the robot.

        if state == STATE_TRACK and tof_close_count >= TOF_CLOSE_CONSECUTIVE:
            tof_arrived = True

        out_tof_close = 1 if (state == STATE_TRACK and tof_arrived) else 0

        # --------------------- Blob overlay + centroid ----------------
        if target is not None:
            bx = target.cx()
            by = target.cy()
            cx_norm = norm_byte(bx, img.width())
            cy_norm = norm_byte(by, img.height())
            last_cx_norm = cx_norm
            last_cy_norm = cy_norm
            img.draw_rectangle(target.rect(), color=(255, 255, 255))
            img.draw_cross(bx, by, color=(255, 255, 255))
            img.draw_string(bx + 2, by + 2, "px=%d" % target.pixels(),
                            color=(255, 255, 255))

        # ---------------------- Outbound packet bytes -----------------
        if state == STATE_SEARCH:
            out_status = 0
            out_cx = NOT_VISIBLE_CENTER_BYTE
            out_cy = NOT_VISIBLE_CENTER_BYTE
        elif state == STATE_VERIFY:
            # Freeze the neck but do NOT pull it toward any centroid yet.
            out_status = 1
            out_cx = NOT_VISIBLE_CENTER_BYTE
            out_cy = NOT_VISIBLE_CENTER_BYTE
        else:  # STATE_TRACK
            out_status = 1
            out_cx = last_cx_norm
            out_cy = last_cy_norm

        # size_norm: distance proxy. target.pixels() // 256 capped at
        # 255 so it survives in a single byte across the whole useful
        # range (iPad at 8 ft -> ~10, iPad nearly fills the frame ->
        # ~250). 0 is reserved for "no candidate blob this frame" so
        # the Nano can distinguish "very far iPad" (size_norm small but
        # nonzero) from "no iPad at all" (size_norm == 0).
        if target is not None:
            try:
                out_size = min(255, target.pixels() // 256)
            except Exception:
                # Same defensive handling as choose_target_blob: a stale
                # blob handle can raise on .pixels(). Treat as no info.
                out_size = 0
        else:
            out_size = 0

        # --------------------------- LEDs -----------------------------
        if led_override.active(now_ms):
            # Nano demo owns the eye. Vision keeps running underneath.
            r_on, g_on, b_on = led_scene_pattern(led_override.scene, now_ms)
            red_led.on() if r_on else red_led.off()
            green_led.on() if g_on else green_led.off()
            blue_led.on() if b_on else blue_led.off()
        elif state == STATE_TRACK and tof_arrived:
            # "Found object, arrived within 1 ft" -- flash blue.
            red_led.off()
            green_led.off()
            if (now_ms // TOF_FOUND_FLASH_MS) % 2:
                blue_led.on()
            else:
                blue_led.off()
        elif state == STATE_TRACK:
            red_led.off()
            green_led.on()
            blue_led.off()
        else:
            red_led.on()
            green_led.off()
            blue_led.off()

        # ------------------------- Debug print ------------------------
        if time.ticks_diff(now_ms, last_debug_ms) >= 200:
            last_debug_ms = now_ms
            if state == STATE_TRACK and target is not None:
                _tof_str = ("tof=%dmm ARRIVED" % last_tof_mm) if tof_arrived else (
                    "tof=%smm" % (str(last_tof_mm) if last_tof_mm is not None else "?"))
                print("[%s] cx_n=%d cy_n=%d px=%d size_n=%d %s"
                      % (STATE_NAMES[state], out_cx, out_cy,
                         target.pixels(), out_size, _tof_str))
            elif state == STATE_VERIFY:
                print("[%s] hits=%d/%d age=%dms"
                      % (STATE_NAMES[state], verify_hit_count,
                         LOCK_CONFIRM_FRAMES,
                         time.ticks_diff(now_ms, verify_started_ms)))
            else:
                # SEARCH state diagnostic: structured candidate report so
                # we can SEE why each color blob did or did not survive
                # the geometry filter. "n" is total color-matching blobs
                # from find_blobs; the reject= counts are how many were
                # killed by each geometry stage; "best" is the chosen
                # survivor (or NONE) with its shape stats.
                if cand_diag["n_blobs"] == 0:
                    best_str = "NONE"
                elif target is None:
                    best_str = "NONE_after_geo"
                else:
                    best_str = ("px=%d ar=%.2f density=%.2f elong=%.2f"
                                % (cand_diag["best_pixels"],
                                   cand_diag["best_ar"],
                                   cand_diag["best_density"],
                                   cand_diag["best_elongation"]))
                print("[%s] n=%d reject={wrong_ar:%d, low_density:%d, too_round:%d, too_elongated:%d} best={%s} cooldown=%dms"
                      % (STATE_NAMES[state],
                         cand_diag["n_blobs"],
                         cand_diag["wrong_ar"],
                         cand_diag["low_density"],
                         cand_diag["too_round"],
                         cand_diag["too_elongated"],
                         best_str,
                         max(0, time.ticks_diff(cooldown_until_ms, now_ms))))

        # ----------------------- Send to Nano -------------------------
        # 6-byte frame: [marker, status, cx_norm, cy_norm, size_norm,
        # tof_close]. Both sides MUST agree on frame length; grew from
        # 5 to 6 on 2026-06-27 when the onboard VL53L1X close-stop
        # was added.
        if ENABLE_LINK_OUTPUT and uart is not None:
            try:
                last_packet = bytes([LINK_MARKER, out_status, out_cx, out_cy,
                                     out_size, out_tof_close])
                uart.write(last_packet)
            except Exception as e:
                # UART.write() shouldn't normally fail, but if it does
                # we don't want one bad write to kill the FSM.
                print("UART send failed:", e)

        time.sleep_ms(LOOP_SLEEP_MS)


main()
