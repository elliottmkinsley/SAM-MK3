// Automoton Demos - Nano: Bluetooth LE link to Walk Studio.
//
// A plain "UART over BLE" pipe (Nordic UART Service UUIDs, so generic
// phone apps like nRF Connect can also see it). It carries EXACTLY the
// same 0xBC desktop packets as the USB cable -- the packet parser and
// handlers in nano_demo.ino don't care which wire a byte came from;
// replies go back out the wire the request arrived on.
//
//   RX characteristic (PC -> Nano): write / write-without-response
//   TX characteristic (Nano -> PC): notify
//
// Both directions are a byte stream split into <= 20-byte chunks (the
// default BLE ATT MTU of 23 minus 3), so no MTU negotiation is needed.
// ArduinoBLE's HCI layer waits for a free buffer before each
// notification, so back-to-back chunks are not dropped.
//
// Safety: if the Bluetooth link drops while the robot is being driven
// in FAST_TROT, the drive command is zeroed and the trot ramps down to
// standing. Demos keep running (they don't need the laptop).

static const char BLE_DEVICE_NAME[] = "Automoton";

BLEService        g_bleUart("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLECharacteristic g_bleRx("6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
                          BLEWrite | BLEWriteWithoutResponse, 20);
BLECharacteristic g_bleTx("6E400003-B5A3-F393-E0A9-E50E24DCCA9E",
                          BLENotify, 20);

static bool              g_bleOk         = false;
static volatile bool     g_bleDropped    = false;
static uint8_t           g_bleRing[512];
static volatile uint16_t g_bleHead       = 0;   // write index
static volatile uint16_t g_bleTail       = 0;   // read index

// Called from inside BLE.poll() once per incoming write, so even two
// writes arriving between loop passes are both captured.
static void onBleRxWritten(BLEDevice, BLECharacteristic chr) {
  const uint8_t* data = chr.value();
  const int len = chr.valueLength();
  for (int i = 0; i < len; i++) {
    const uint16_t next = (g_bleHead + 1) % sizeof(g_bleRing);
    if (next == g_bleTail) break;   // full: drop (parser re-syncs on 0xBC)
    g_bleRing[g_bleHead] = data[i];
    g_bleHead = next;
  }
}

static void onBleConnect(BLEDevice) {
  g_bleTail = g_bleHead;   // discard any half packet from a previous session
}

static void onBleDisconnect(BLEDevice) {
  g_bleDropped = true;
  BLE.advertise();         // be discoverable again straight away
}

// 0 = not started / failed, 1 = advertising, 2 = central connected
static uint8_t g_bleInitTries = 0;

void bleInit() {
  // Retry: the radio occasionally isn't ready on the very first call
  // right after power-up.
  bool started = false;
  for (g_bleInitTries = 1; g_bleInitTries <= 5 && !started; g_bleInitTries++) {
    started = BLE.begin();
    if (!started) delay(200);
  }
  if (!started) {
    g_bleOk = false;       // robot still works over USB
    if (Serial) Serial.println("bluetooth: BLE.begin() FAILED after 5 tries");
    return;
  }
  BLE.setLocalName(BLE_DEVICE_NAME);
  BLE.setDeviceName(BLE_DEVICE_NAME);
  BLE.setAdvertisedService(g_bleUart);
  g_bleUart.addCharacteristic(g_bleRx);
  g_bleUart.addCharacteristic(g_bleTx);
  BLE.addService(g_bleUart);
  g_bleRx.setEventHandler(BLEWritten, onBleRxWritten);
  BLE.setEventHandler(BLEConnected, onBleConnect);
  BLE.setEventHandler(BLEDisconnected, onBleDisconnect);
  // Link robustness. An iPad opens the link with a 30 ms interval and
  // only a 0.72 s supervision timeout: miss radio packets for 0.72 s
  // (servo noise, a leg or the battery shading the antenna) and the
  // link is declared dead. Ask for a 4 s timeout so the link rides
  // through those gaps, and an Apple-legal 15..30 ms interval (the
  // old 7.5 ms minimum breaks Apple's rules, so iOS could refuse the
  // whole request). Units: interval 1.25 ms, timeout 10 ms.
  BLE.setConnectionInterval(12, 24);
  BLE.setSupervisionTimeout(400);
  const int adv = BLE.advertise();
  g_bleOk = true;
  if (Serial) {
    Serial.print("bluetooth: begin ok (try ");
    Serial.print(g_bleInitTries - 1);
    Serial.print("), advertise() = ");
    Serial.print(adv);
    Serial.print(", address ");
    Serial.println(BLE.address());
  }
}

uint8_t bleState() {
  if (!g_bleOk) return 0;
  return BLE.connected() ? 2 : 1;
}

void blePoll() {
  if (g_bleOk) BLE.poll();
}

bool bleReady() {
  return g_bleOk;
}

bool bleConnected() {
  return g_bleOk && BLE.connected();
}

// True once after the central disconnects.
bool bleTakeDropped() {
  if (!g_bleDropped) return false;
  g_bleDropped = false;
  return true;
}

int bleAvailable() {
  return (g_bleHead + sizeof(g_bleRing) - g_bleTail) % sizeof(g_bleRing);
}

int bleRead() {
  if (g_bleHead == g_bleTail) return -1;
  const uint8_t b = g_bleRing[g_bleTail];
  g_bleTail = (g_bleTail + 1) % sizeof(g_bleRing);
  return b;
}

void bleWrite(const uint8_t* data, int len) {
  if (!bleConnected() || !g_bleTx.subscribed()) return;
  while (len > 0) {
    const int n = len > 20 ? 20 : len;
    g_bleTx.writeValue(data, n);
    data += n;
    len  -= n;
  }
}
