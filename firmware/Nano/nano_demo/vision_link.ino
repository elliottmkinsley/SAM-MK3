// S.A.M. MK3 | Observations from the Nicla Vision.
//
// Wire format (6 bytes per frame, UART4 @ NICLA_LINK_BAUD):
//   byte 0 : 0xAA               LINK_MARKER
//   byte 1 : status             0 = SEARCH, 1 = LOCK (VERIFY freeze or TRACK)
//                               Nano AUTO_FOLLOW requires status=1 AND cx!=128
//   byte 2 : cx_norm            blob centroid x mapped to 0..255
//   byte 3 : cy_norm            blob centroid y mapped to 0..255
//   byte 4 : size_norm          target.pixels() // 256 capped at 255
//   byte 5 : tof_close          1 = Nicla VL53L1X says target <= 1 ft
//                                while in TAG_TRACK. Authoritative
//                                close-range leg halt for AUTO_FOLLOW.
//
// Frame length grew 4->5 on 2026-06-26 (size_norm), 5->6 on 2026-06-27
// (tof_close). Reflash Nicla AND Nano together.
//
// Wiring (same as V1):
//   Nicla SDA pad (UART4 TX) -> Nano A4 (NiclaSerial RX)
//   Nicla GND                -> Nano GND
//   Nicla SCL pad            -> Nano A5 (LED return channel)
//
// NICLA_LINK_BAUD MUST match Nicla/main.py's UART_BAUD constant. They
// have been validated together at 57600 (the proven battery-standalone
// baud from V1's 2026-06-07 checkpoint). Do not raise without re-
// testing on battery; 115200 corrupts bytes when there is no USB
// ground reference.

#include "pinDefinitions.h"

static const unsigned long NICLA_LINK_BAUD     = 57600;
static const uint8_t       NICLA_LINK_MARKER   = 0xAA;
static const unsigned long NICLA_LINK_STALE_MS = 500;

// 0..255 byte sent by the Nicla when no target is visible. We surface
// 128 (frame center) as a safe "no info" value so the neck PD's error
// term is zero and the controller naturally idles.
static const uint8_t       NICLA_NOT_VISIBLE_CENTER_BYTE = 128;

// Custom UARTE on pin A4. Same construction Automoton V1 used. The
// mbed core's `arduino::UART` constructor lets us route a UART
// peripheral to any pin via PSEL; this leaves the Nano's `Serial1`
// (D0/D1) free to talk to the Uno.
// DEMOS CHANGE: TX is now routed to A5 (was NC) so the Nano can send
// LED scene packets back to the Nicla's SCL pad (UART4 RX). RX on A4 is
// unchanged. See led.ino.
arduino::UART NiclaSerial(digitalPinToPinName(A5), digitalPinToPinName(A4), NC, NC);

// Latest values committed by the parser. Written here by
// pollNiclaUart(), read by neck.ino + main.ino.
uint8_t  g_vision_status      = 0;
uint8_t  g_vision_cx_norm     = NICLA_NOT_VISIBLE_CENTER_BYTE;
uint8_t  g_vision_cy_norm     = NICLA_NOT_VISIBLE_CENTER_BYTE;
uint8_t  g_vision_size_norm   = 0;     // 0 = no candidate blob this frame
uint8_t  g_vision_tof_close   = 0;     // 1 = Nicla ToF says <= 1 ft while locked
uint32_t g_vision_packet_ms   = 0;     // millis() of the last complete frame
uint32_t g_vision_frame_count = 0;     // monotonic counter of complete frames
uint32_t g_vision_byte_count  = 0;     // every byte off the wire, valid or not

// Inbound parser state. 6-state FSM (grew 4->5 on 2026-06-26 size_norm,
// 5->6 on 2026-06-27 tof_close).
enum NiclaParseState : uint8_t {
  NICLA_WAIT_MARKER = 0,
  NICLA_READ_STATUS = 1,
  NICLA_READ_CX     = 2,
  NICLA_READ_CY     = 3,
  NICLA_READ_SIZE   = 4,
  NICLA_READ_TOF    = 5,
};
static NiclaParseState g_nicla_parse_state = NICLA_WAIT_MARKER;
static uint8_t         g_nicla_parse_status = 0;
static uint8_t         g_nicla_parse_cx     = NICLA_NOT_VISIBLE_CENTER_BYTE;
static uint8_t         g_nicla_parse_cy     = NICLA_NOT_VISIBLE_CENTER_BYTE;
static uint8_t         g_nicla_parse_size   = 0;

void setupNiclaLink() {
  // The Nano needs the internal
  // pull-up on A4 to anchor the idle line. On battery (no USB ground
  // reference) the line floated just enough during bit transitions to
  // corrupt frames. The Nicla's TX is push-pull through its NTS0304
  // shifter so a weak ~13 k pull-up doesn't fight it.
  pinMode(A4, INPUT_PULLUP);
  NiclaSerial.begin(NICLA_LINK_BAUD);
}

// Drain anything the Nicla has sent us since the last call. Call this
// once per main-loop iteration.
void pollNiclaUart() {
  while (NiclaSerial.available() > 0) {
    uint8_t b = (uint8_t)NiclaSerial.read();
    g_vision_byte_count++;

    switch (g_nicla_parse_state) {
      case NICLA_WAIT_MARKER:
        if (b == NICLA_LINK_MARKER) {
          g_nicla_parse_state = NICLA_READ_STATUS;
        }
        break;

      case NICLA_READ_STATUS:
        g_nicla_parse_status = (b != 0) ? 1 : 0;
        g_nicla_parse_state  = NICLA_READ_CX;
        break;

      case NICLA_READ_CX:
        g_nicla_parse_cx    = b;
        g_nicla_parse_state = NICLA_READ_CY;
        break;

      case NICLA_READ_CY:
        // Stash; commit happens on the SIZE byte so the frame is
        // atomic from the consumer's point of view.
        g_nicla_parse_cy    = b;
        g_nicla_parse_state = NICLA_READ_SIZE;
        break;

      case NICLA_READ_SIZE:
        g_nicla_parse_size   = b;
        g_nicla_parse_state  = NICLA_READ_TOF;
        break;

      case NICLA_READ_TOF:
        g_vision_status      = g_nicla_parse_status;
        g_vision_cx_norm     = g_nicla_parse_cx;
        g_vision_cy_norm     = g_nicla_parse_cy;
        g_vision_size_norm   = g_nicla_parse_size;
        g_vision_tof_close   = (b != 0) ? 1 : 0;
        g_vision_packet_ms   = millis();
        g_vision_frame_count++;
        g_nicla_parse_state  = NICLA_WAIT_MARKER;
        break;
    }
  }
}

// Stale-link guard. If the Nicla has gone quiet for more than
// NICLA_LINK_STALE_MS we treat the vision feed as "no target" so the
// neck reverts to sweeping rather than aiming at a stale heading.
// This mirrors V1's Nano relay behaviour byte-for-byte (V1 forced
// status=0, cx=128 on stale; we do the same in the getters below).
bool visionLinkStale(uint32_t now_ms) {
  return (g_vision_packet_ms == 0)
      || ((now_ms - g_vision_packet_ms) > NICLA_LINK_STALE_MS);
}

uint8_t visionEffectiveStatus(uint32_t now_ms) {
  return visionLinkStale(now_ms) ? 0 : g_vision_status;
}

uint8_t visionEffectiveCx(uint32_t now_ms) {
  return visionLinkStale(now_ms) ? NICLA_NOT_VISIBLE_CENTER_BYTE
                                 : g_vision_cx_norm;
}

// size_norm staleness convention differs from cx: when the link
// goes stale we surface 0 (not the "center" default) because 0 is
// reserved for "no candidate" upstream. A consumer asking
// visionEffectiveSize() should always read it as "best estimate of
// distance proxy RIGHT NOW; treat 0 as no info."
uint8_t visionEffectiveSize(uint32_t now_ms) {
  return visionLinkStale(now_ms) ? 0 : g_vision_size_norm;
}

// 1 when Nicla reports ToF <= 1 ft while vision-locked; 0 on stale
// link or when Nicla clears the flag (iPad moved back).
bool visionEffectiveTofClose(uint32_t now_ms) {
  if (visionLinkStale(now_ms)) {
    return false;
  }
  return g_vision_tof_close != 0;
}
