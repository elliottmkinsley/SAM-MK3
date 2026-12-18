// Shared types for the Automoton Demos Nano sketch.
//
// These live in a header (not an .ino) because the Arduino builder
// auto-generates function prototypes at the top of the merged sketch;
// any struct used in a function signature must already be declared by
// then, which only works for types that come from an #include.
#pragma once
#include <Arduino.h>

struct TrotParams {
  uint16_t cycleMs;   // full gait cycle (one step per diagonal)
  float    liftDeg;   // foot clearance via the upper servo
  float    fwdDeg;    // reach in front of neutral (lower servo)
  float    backDeg;   // push behind neutral (lower servo)
  float    duty;      // stance fraction per leg (0.5 = pure trot)
};

// LED "scenes". The Nano shows them on its own onboard RGB LED and
// also streams them to the Nicla (whose LED is the robot's "eye") over
// the Nano A5 -> Nicla SCL-pad back channel.
enum LedScene : uint8_t {
  SCENE_OFF        = 0,
  SCENE_RED        = 1,
  SCENE_GREEN      = 2,
  SCENE_BLUE       = 3,
  SCENE_RED_SCAN   = 4,   // red, short blink-off every 500 ms ("scanning")
  SCENE_BLUE_FLASH = 5,   // blue 250 ms on / 250 ms off ("found it")
  SCENE_PURPLE     = 6,
  SCENE_CYAN       = 7,
  SCENE_YELLOW     = 8,
  SCENE_WHITE      = 9,
  SCENE_RAINBOW    = 10,  // cycles colours every 150 ms
  SCENE_LOCK_FLICK = 11,  // fast red/green alternation ("target acquired")
  SCENE_RELEASE    = 255  // stop overriding; Nicla shows its own vision LEDs
};

// Desktop 0xBC packet parser state, one per wire (USB, Bluetooth).
// 224 = DESKTOP_MAX_PAYLOAD in nano_demo.ino.
struct DesktopParser {
  uint8_t state;        // 0 marker, 1 type, 2 length, 3 payload, 4 checksum
  uint8_t packetType;
  uint8_t payloadLen;
  uint8_t payloadIndex;
  uint8_t payload[224];
};
