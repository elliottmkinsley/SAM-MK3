// Automoton V2 - Uno UART receive from the Nano.
//
// Wiring (unchanged from V1 / calibration GUI Self Balance):
//   NANO TX1 (pin 1)  --->  UNO RX0 (pin 0, hardware UART)
//   UNO  TX0 (pin 1)  --->  NANO RX1 (pin 0, hardware UART)
//   NANO GND          --->  UNO GND
//
// Wire-protocol (9 values, no checksum):
//   byte  0      : 0xAA                start-of-frame marker
//   bytes 1..32  : 8 little-endian floats     leg target angles (deg)
//   byte  33     : uint8_t                   neck target angle (0..180)
//
// Total payload: 33 bytes after the marker -> 34 bytes on the wire.
//
// V2 frame change vs the calibration GUI's frame:
//   GUI sent 0xAA + 32 bytes (8 floats). V2 appends one extra byte for
//   the neck angle so the Nano can drive the neck servo through the
//   Uno without rewiring the neck off Uno D3. Keeping the same 0xAA
//   marker is fine because nothing else on this wire emits 0xAA.

// Must match Nano/main/comms.ino NANO_UNO_BAUD. 250000 divides the
// Uno's 16 MHz clock exactly (0% error).
const long COMM_BAUD = 250000;

bool setupSerial() {
  Serial.begin(COMM_BAUD);
  return true;
}

// Returns a pointer to a 9-element float buffer (legs[0..7], neck=[8])
// when a complete frame has been received, or nullptr otherwise.
//
// Frame-incomplete handling: once the 0xAA marker has been consumed,
// this function will BLOCK in a `while (!Serial.available()) { }` loop
// until the remaining 33 payload bytes arrive. This mirrors the
// behaviour of the calibration GUI's `receiveRobotValues()` and is
// safe because the Nano sends every byte of a frame back-to-back at
// 250000 (~40 us/byte, ~1.4 ms for the whole 33 bytes); the Uno will
// not get stuck for longer than that. If the wire is severed mid-
// frame the Uno will hang here -- a non-issue at the bench since
// power-cycling resets the Uno.
float* receiveRobotValues() {
  if (!Serial.available()) return nullptr;

  int b = Serial.read();
  if (b != 0xAA) return nullptr;

  static float target[9];

  // Read 8 floats as 32 raw bytes (little-endian, matches the Nano's
  // `Serial1.write((uint8_t*)&values, 32)`).
  uint8_t* raw = (uint8_t*)target;
  const size_t legBytes = 8 * sizeof(float);
  for (size_t i = 0; i < legBytes; i++) {
    while (!Serial.available()) { }
    raw[i] = (uint8_t)Serial.read();
  }

  // Read the 9th value: neck angle as a single byte 0..180. Stored
  // back into the same float array so downstream `moveRobot` /
  // `targetInRange` only has to deal with one type.
  while (!Serial.available()) { }
  target[8] = (float)((uint8_t)Serial.read());

  return target;
}
