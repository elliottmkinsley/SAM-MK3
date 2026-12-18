// Automoton Demos - Nano: LED scenes.
//
// Two outputs for every scene:
//   1. The Nano 33 BLE's onboard RGB LED (always works, no wiring).
//   2. The Nicla Vision's RGB LED (the robot's "eye"), via a back
//      channel from Nano A5 (UART TX) to Nicla SCL (UART4 RX).
//      The demo Nicla main.py listens for it and overrides its own
//      vision LEDs while packets keep arriving.
//
// Packet (Nano -> Nicla), 3 bytes, re-sent every LED_TX_PERIOD_MS:
//   [0xC5, scene, scene ^ 0xFF]
// The Nicla drops the override ~600 ms after the last packet, so
// sending SCENE_RELEASE (= stop transmitting) hands the LED back to the
// normal vision FSM.

extern arduino::UART NiclaSerial;   // vision_link.ino

static const uint8_t       LED_LINK_MARKER  = 0xC5;
static const unsigned long LED_TX_PERIOD_MS = 100;

static uint8_t       g_ledScene      = SCENE_RELEASE;
static unsigned long g_ledLastTxMs   = 0;

void ledInit() {
  pinMode(LEDR, OUTPUT);
  pinMode(LEDG, OUTPUT);
  pinMode(LEDB, OUTPUT);
  // Active-low on the Nano 33 BLE: HIGH = off.
  digitalWrite(LEDR, HIGH);
  digitalWrite(LEDG, HIGH);
  digitalWrite(LEDB, HIGH);
}

void ledSet(uint8_t scene) {
  if (scene != g_ledScene) {
    g_ledScene    = scene;
    g_ledLastTxMs = 0;   // push the change out immediately
  }
}

uint8_t ledGet() {
  return g_ledScene;
}

// Shared pattern math (the Nicla runs an identical copy in Python).
static void ledPattern(uint8_t scene, unsigned long nowMs, bool& r, bool& g, bool& b) {
  r = g = b = false;
  switch (scene) {
    case SCENE_RED:        r = true; break;
    case SCENE_GREEN:      g = true; break;
    case SCENE_BLUE:       b = true; break;
    case SCENE_RED_SCAN:   r = (nowMs % 500) < 420; break;
    case SCENE_BLUE_FLASH: b = ((nowMs / 250) % 2) == 0; break;
    case SCENE_PURPLE:     r = true; b = true; break;
    case SCENE_CYAN:       g = true; b = true; break;
    case SCENE_YELLOW:     r = true; g = true; break;
    case SCENE_WHITE:      r = true; g = true; b = true; break;
    case SCENE_RAINBOW: {
      const uint8_t k = (nowMs / 150) % 6;
      r = (k == 0 || k == 1 || k == 5);
      g = (k == 1 || k == 2 || k == 3);
      b = (k == 3 || k == 4 || k == 5);
      break;
    }
    case SCENE_LOCK_FLICK:
      if (((nowMs / 90) % 2) == 0) r = true; else g = true;
      break;
    default: break;  // SCENE_OFF / SCENE_RELEASE
  }
}

void ledUpdate(unsigned long nowMs) {
  bool r, g, b;
  ledPattern(g_ledScene, nowMs, r, g, b);
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);

  if (g_ledScene == SCENE_RELEASE) return;   // let the Nicla time out
  if (g_ledLastTxMs != 0 && (nowMs - g_ledLastTxMs) < LED_TX_PERIOD_MS) return;
  g_ledLastTxMs = nowMs ? nowMs : 1;
  const uint8_t pkt[3] = { LED_LINK_MARKER, g_ledScene, uint8_t(g_ledScene ^ 0xFF) };
  NiclaSerial.write(pkt, 3);
}
